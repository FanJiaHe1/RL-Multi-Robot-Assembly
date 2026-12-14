"""Single-owner loopback-only executor for a copied RoboDK station.

Reset reopens an immutable snapshot; it is a simulator reset, never an assembly
motion. Full assembly remains blocked. Scope replay is deliberately separate from
the production action registry, and cannot create PRODUCT_COMPLETE.
"""
from __future__ import annotations

import contextlib
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import socket
import subprocess
import sys
import time
import uuid
from typing import Any


class DispatchRejected(RuntimeError):
    pass


def process_identity(pid):
    """Windows PID plus creation time and image path; detects PID reuse."""
    import ctypes
    from ctypes import wintypes
    kernel = ctypes.WinDLL('kernel32', use_last_error=True)
    kernel.OpenProcess.argtypes = [wintypes.DWORD, wintypes.BOOL, wintypes.DWORD]
    kernel.OpenProcess.restype = wintypes.HANDLE
    kernel.CloseHandle.argtypes = [wintypes.HANDLE]
    kernel.GetProcessTimes.argtypes = [wintypes.HANDLE] + [ctypes.POINTER(wintypes.FILETIME)] * 4
    kernel.GetExitCodeProcess.argtypes = [wintypes.HANDLE, ctypes.POINTER(wintypes.DWORD)]
    kernel.QueryFullProcessImageNameW.argtypes = [wintypes.HANDLE, wintypes.DWORD, wintypes.LPWSTR, ctypes.POINTER(wintypes.DWORD)]
    handle = kernel.OpenProcess(0x1000, False, int(pid))
    if not handle:
        error = ctypes.get_last_error()
        if error == 87:  # ERROR_INVALID_PARAMETER: PID no longer exists.
            return None
        raise OSError(error, 'Cannot prove tracked process has ended')
    try:
        exit_code = wintypes.DWORD()
        if not kernel.GetExitCodeProcess(handle, ctypes.byref(exit_code)):
            raise OSError(ctypes.get_last_error(), 'Cannot inspect tracked process status')
        if exit_code.value != 259:
            return None
        created, exited, kerneltime, usertime = [wintypes.FILETIME() for _ in range(4)]
        if not kernel.GetProcessTimes(handle, ctypes.byref(created), ctypes.byref(exited), ctypes.byref(kerneltime), ctypes.byref(usertime)):
            raise OSError(ctypes.get_last_error(), 'Cannot read process creation time')
        length = wintypes.DWORD(32768)
        image_path = ctypes.create_unicode_buffer(length.value)
        if not kernel.QueryFullProcessImageNameW(handle, 0, image_path, ctypes.byref(length)):
            raise OSError(ctypes.get_last_error(), 'Cannot read process image path')
        return {'pid': int(pid), 'created_filetime': (created.dwHighDateTime << 32) | created.dwLowDateTime,
                'image': image_path.value.casefold()}
    finally:
        kernel.CloseHandle(handle)


def terminate_exact_process(expected):
    """Never terminate a recycled PID or a different executable."""
    current = process_identity(expected['pid'])
    if current is None:
        return False
    if current != expected:
        raise DispatchRejected('Refusing to terminate a changed process identity')
    import ctypes
    from ctypes import wintypes
    kernel = ctypes.WinDLL('kernel32', use_last_error=True)
    kernel.OpenProcess.argtypes = [wintypes.DWORD, wintypes.BOOL, wintypes.DWORD]
    kernel.OpenProcess.restype = wintypes.HANDLE
    kernel.TerminateProcess.argtypes = [wintypes.HANDLE, wintypes.UINT]
    kernel.CloseHandle.argtypes = [wintypes.HANDLE]
    handle = kernel.OpenProcess(0x0001 | 0x1000, False, expected['pid'])
    if not handle:
        if process_identity(expected['pid']) is None:
            return False
        raise OSError(ctypes.get_last_error(), 'Cannot stop tracked child')
    try:
        current = process_identity(expected['pid'])
        if current is None:
            return False
        if current != expected:
            raise DispatchRejected('Process identity changed before termination')
        if not kernel.TerminateProcess(handle, 1):
            raise OSError(ctypes.get_last_error(), 'Could not stop tracked child')
    finally:
        kernel.CloseHandle(handle)


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def atomic_json(path, data):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temp = path.with_suffix(path.suffix + '.tmp')
    temp.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding='utf-8')
    os.replace(temp, path)


def compare_snapshots(expected, actual, tolerance=1e-5, trail=''):
    """Float comparisons use a declared absolute tolerance, not a text hash."""
    issues = []
    if isinstance(expected, dict) and isinstance(actual, dict):
        if set(expected) != set(actual):
            issues.append(trail + ': key set changed')
        for key in expected.keys() & actual.keys():
            issues += compare_snapshots(expected[key], actual[key], tolerance, trail + '/' + key)
    elif isinstance(expected, list) and isinstance(actual, list):
        if len(expected) != len(actual):
            issues.append(trail + ': count changed')
        for i, (a, b) in enumerate(zip(expected, actual)):
            issues += compare_snapshots(a, b, tolerance, trail + '/' + str(i))
    elif isinstance(expected, (int, float)) and isinstance(actual, (int, float)):
        if not math.isfinite(float(expected)) or not math.isfinite(float(actual)) or abs(expected - actual) > tolerance:
            issues.append(trail + ': numeric mismatch')
    elif expected != actual:
        issues.append(trail + ': value mismatch')
    return issues


class EofSocket(socket.socket):
    def recv(self, size, flags=0):
        value = super().recv(size, flags)
        if size and not value:
            raise ConnectionResetError('RoboDK closed its API socket')
        return value


class RoboDKExecutionBackend:
    PORT = 20503
    HOST = '127.0.0.1'
    SCOPES = {
        'right_infeed_130': ('validate_right_infeed_segment.py', 'Right_Infeed_Path_Validation.json',
                            'PASS_130MM_INFEED_TRANSPORT', 'Right_Infeed_Arrived.rdk'),
        'base_transfer': ('validate_fr5_base_transfer.py', 'FR5_Base_Transfer_After_Repair.json',
                          'GEOMETRIC_BASE_TRANSFER_PASS_CONDITIONAL', 'FR5_Base_Transfer_Completed.rdk'),
    }

    def __init__(self, root, source=None):
        self.root = Path(root).resolve()
        self.paths = {}
        if (self.root / 'config' / 'paths.yaml').exists():
            import yaml
            self.paths = yaml.safe_load((self.root / 'config' / 'paths.yaml').read_text(encoding='utf-8'))
            if self.paths.get('robodk_host') != '127.0.0.1' or self.paths.get('offline_only') is not True:
                raise DispatchRejected('paths.yaml must require loopback offline simulation')
            self.PORT = int(self.paths.get('robodk_port', self.PORT))
            if not 1024 <= self.PORT <= 65535 or self.PORT in [20500, 20501, 20502]:
                raise DispatchRejected('A dedicated RL API port is required')
            if (self.root / self.paths.get('project_root', '.')).resolve() != self.root:
                raise DispatchRejected('paths.yaml project_root disagrees with explicit root')
        self.source = Path(source).resolve() if source else (self.root / self.paths.get('source_root', '../SB_IAR_ScrewFeed')).resolve()
        self.package = self.root / 'working_stations' / 'replay'
        self.project = self.package / 'Project' / 'integrated_repair'
        self.station_path = self.project / 'Group14_3Robot_Repaired.rdk'
        self.baseline = self.root / 'working_stations' / 'immutable' / 'Group14_3Robot_Repaired.rdk'
        self.state_file = self.root / 'data' / 'reset_logic_state.json'
        self.owner_file = self.root / 'working_stations' / 'owner.json'
        self.latch_file = self.root / 'working_stations' / 'dispatch_error.json'
        self.integrity_file = self.root / 'data' / 'reset_executor_integrity.json'
        self.child_marker = self.root / 'working_stations' / 'active_child.json'
        self.active_process = None
        self.link = None
        self._lock_file = None
        self._prepared = False

    @contextlib.contextmanager
    def ownership(self):
        """Windows OS file lock is released even after a crashed Python owner."""
        import msvcrt
        self.root.joinpath('working_stations').mkdir(parents=True, exist_ok=True)
        with open(self.root / 'working_stations' / 'executor.lock', 'a+b') as handle:
            handle.seek(0, 2)
            if handle.tell() == 0:
                handle.write(b'0')
                handle.flush()
            handle.seek(0)
            try:
                msvcrt.locking(handle.fileno(), msvcrt.LK_NBLCK, 1)
            except OSError as exc:
                raise DispatchRejected('Another process owns this project RoboDK executor') from exc
            self._lock_file = handle
            try:
                yield self
            finally:
                self._lock_file = None
                handle.seek(0)
                msvcrt.locking(handle.fileno(), msvcrt.LK_UNLCK, 1)

    def _assert_owner(self):
        if self._lock_file is None:
            raise DispatchRejected('Executor operation requires single-owner lock')

    def prepare(self):
        """Copy only the current immutable input, config and known local scripts."""
        self._assert_owner()
        source_project = self.source / 'Project' / 'integrated_repair'
        source_rdk = source_project / self.station_path.name
        if not source_rdk.is_file():
            raise FileNotFoundError(source_rdk)
        self.project.mkdir(parents=True, exist_ok=True)
        self.baseline.parent.mkdir(parents=True, exist_ok=True)
        if self.baseline.exists() and sha256(self.baseline) != sha256(source_rdk):
            raise DispatchRejected('Source scene changed: explicit new scene version required')
        if not self.baseline.exists():
            shutil.copy2(source_rdk, self.baseline)
        if not self.station_path.exists():
            shutil.copy2(self.baseline, self.station_path)
        for folder, suffix in [('scripts', '.py'), ('config', '.yaml'), ('data', '.json')]:
            dest = self.project / folder
            dest.mkdir(exist_ok=True)
            for original in (source_project / folder).glob('*' + suffix):
                target = dest / original.name
                if not target.exists():
                    shutil.copy2(original, target)
        self.project.joinpath('evidence').mkdir(exist_ok=True)
        env = self.package / 'Environment'
        env.mkdir(exist_ok=True)
        for name in ['portable_config.py']:
            if not (env / name).exists():
                shutil.copy2(self.source / 'Environment' / name, env / name)
        settings = json.loads((self.source / 'Environment' / 'local_settings.json').read_text(encoding='utf-8-sig'))
        settings.update(api_host=self.HOST, api_port=self.PORT, python_exe=sys.executable,
                        robodk_exe=self.paths.get('robodk_executable', settings['robodk_exe']))
        atomic_json(env / 'local_settings.json', settings)
        # This copy-only compatibility fix adds EOF detection to the old API's
        # recv loop. No movement, collision, geometry or speed change is made.
        repair = self.project / 'scripts' / 'repair_common.py'
        original = (source_project / 'scripts' / repair.name).read_text(encoding='utf-8-sig')
        if 'com_object=RL_EofSocket' not in original:
            original = original.replace('from robodk.robolink import *',
                'from robodk.robolink import *\nimport socket\nclass RL_EofSocket(socket.socket):\n def recv(self,size,flags=0):\n  data=super().recv(size,flags)\n  if size and not data:raise ConnectionResetError("RoboDK EOF")\n  return data')
            original = original.replace("port=int(CFG['api_port']))", "port=int(CFG['api_port']),com_object=RL_EofSocket)")
            if not self.integrity_file.exists():
                repair.write_text(original, encoding='utf-8')
        protected = {'scripts/' + p.name: sha256(p) for p in sorted((source_project / 'scripts').glob('*.py'))}
        protected['scripts/repair_common.py'] = sha256(repair)
        for name in ['Integrated_Collision_Map.json', 'Infeed_Allocation.json', 'Safe_Home_Probe.json', 'Final_CAD_Poses.json', 'Screw_Infeed_Configuration.json']:
            protected['data/' + name] = sha256(source_project / 'data' / name)
        if not self.integrity_file.exists():
            pins = {'schema': 'offline-executor-integrity-v1', 'scene_sha256': sha256(source_rdk), 'protected_files': protected}
            fingerprint = self.root / 'data' / 'reset_initial_fingerprint.json'
            if fingerprint.exists():
                pins['initial_fingerprint_sha256'] = sha256(fingerprint)
            atomic_json(self.integrity_file, pins)
        self.verify_integrity()
        manifest = {'source': str(source_rdk), 'source_sha256': sha256(source_rdk),
                    'baseline_sha256': sha256(self.baseline), 'api_port': self.PORT,
                    'copy_only_patches': ['repair_common.py EOF-aware socket'],
                    'source_reset_blocker': 'Cell_Reset_State.json belongs to previous layout; no complete tested checkpoint',
                    'reset_method': 'Close/reopen current immutable snapshot, re-resolve names/types, restore exact approved map and new logical state'}
        atomic_json(self.root / 'data' / 'reset_source_manifest.json', manifest)
        self._prepared = True
        return settings

    def verify_integrity(self):
        if not self.integrity_file.is_file():
            raise DispatchRejected('Missing executor integrity registration')
        pins = json.loads(self.integrity_file.read_text(encoding='utf-8'))
        if not self.baseline.exists() or sha256(self.baseline) != pins['scene_sha256']:
            raise DispatchRejected('Immutable scene differs from registered evidence')
        for relative, expected in pins['protected_files'].items():
            file = (self.project / relative).resolve()
            if not file.is_relative_to(self.project.resolve()) or not file.is_file() or sha256(file) != expected:
                raise DispatchRejected(f'Executor input changed after registration: {relative}')
        if pins.get('initial_fingerprint_sha256'):
            fingerprint = self.root / 'data' / 'reset_initial_fingerprint.json'
            if not fingerprint.is_file() or sha256(fingerprint) != pins['initial_fingerprint_sha256']:
                raise DispatchRejected('Registered initial fingerprint changed')
        return pins

    @staticmethod
    def _listening(port):
        try:
            with socket.create_connection(('127.0.0.1', port), timeout=1):
                return True
        except OSError:
            return False

    def connect(self):
        self._assert_owner()
        self._ensure_child_stopped()
        from robodk.robolink import Robolink, RUNMODE_SIMULATE, ITEM_TYPE_STATION
        settings = self.prepare()
        if not self._listening(self.PORT):
            startup = subprocess.STARTUPINFO()
            startup.dwFlags |= subprocess.STARTF_USESHOWWINDOW
            startup.wShowWindow = 0
            proc = subprocess.Popen([settings['robodk_exe'], '-NEWINSTANCE', f'-PORT={self.PORT}', str(self.station_path)],
                                    stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                    startupinfo=startup, creationflags=subprocess.CREATE_NO_WINDOW)
            atomic_json(self.owner_file, {'pid': proc.pid, 'port': self.PORT, 'station': str(self.station_path),
                                         'created_by': str(self.root), 'started': time.time()})
        else:
            owner = json.loads(self.owner_file.read_text(encoding='utf-8')) if self.owner_file.exists() else {}
            if owner.get('port') != self.PORT or owner.get('station') != str(self.station_path):
                raise DispatchRejected('Port is occupied by a simulator not owned by this project')
            output = subprocess.check_output(['powershell.exe', '-NoProfile', '-Command',
                f'(Get-NetTCPConnection -State Listen -LocalPort {self.PORT}).OwningProcess'],
                text=True, creationflags=subprocess.CREATE_NO_WINDOW, timeout=15)
            owners = {int(value) for value in output.split() if value.isdigit()}
            if owners != {int(owner['pid'])}:
                raise DispatchRejected('Listening API process differs from the project-owned simulator PID')
        deadline = time.monotonic() + 180
        last_error = None
        while time.monotonic() < deadline:
            try:
                # RoboDK may still be starting. Its Python API can leave a
                # non-connected socket object after an early failed connect.
                if not self._listening(self.PORT):
                    time.sleep(0.2)
                    continue
                Robolink.TIMEOUT = 5
                link = Robolink(robodk_ip=self.HOST, port=self.PORT, args=[], robodk_path='', com_object=EofSocket)
                link.COM.getpeername()  # Prove connection before raising the I/O timeout.
                link.TIMEOUT = 180
                link.COM.settimeout(180)
                if link.RunMode() != RUNMODE_SIMULATE:
                    raise DispatchRejected('RUNMODE_SIMULATE is required')
                if link.ItemList(ITEM_TYPE_STATION, True) != ['Group14_3Robot_Repaired']:
                    raise DispatchRejected('Unexpected open station; refusing access')
                opened = Path(link.getParam('PATH_OPENSTATION')).resolve()
                if opened != self.project.resolve():
                    raise DispatchRejected(f'Station path mismatch: {opened}')
                self.link = link
                return link
            except (OSError, ConnectionError) as exc:
                last_error = exc
                print('RoboDK connection retry:', repr(exc), flush=True)
                time.sleep(0.5)
        raise TimeoutError(f'RoboDK startup timed out: {last_error}')

    def disconnect(self):
        if self.link is not None:
            try:
                self.link.Disconnect()
            finally:
                self.link = None

    def _items(self):
        items = self.link.ItemList()
        mapping = {}
        occurrences = {}
        for obj in items:
            name, kind = obj.Name(), obj.Type()
            lineage = []
            parent = obj.Parent()
            while parent.Valid():
                lineage.append([parent.Name(), parent.Type()])
                parent = parent.Parent()
            path = json.dumps(list(reversed(lineage)) + [[name, kind]], ensure_ascii=False)
            occurrence = occurrences.get(path, 0)
            occurrences[path] = occurrence + 1
            # Display-only duplicated boundary/rotation markers have stable
            # sibling occurrence numbers in the immutable file. Functional
            # objects must still resolve uniquely through _item(name).
            key = (name, kind, path + '#' + str(occurrence))
            mapping[key] = obj
        return mapping

    def _item(self, name):
        matches = [obj for (n, _, _), obj in self._items().items() if n == name]
        if len(matches) != 1:
            raise DispatchRejected(f'Unique object required: {name}')
        return matches[0]

    def _apply_map(self):
        """Apply the unchanged recorded collision rows with same attachment gate."""
        from robodk.robolink import COLLISION_ON
        rows = json.loads((self.project / 'data' / 'Integrated_Collision_Map.json').read_text(encoding='utf-8'))['rows']
        items = {name: obj for (name, _, _), obj in self._items().items()}
        allocation = {row['name']: row for row in json.loads((self.project / 'data' / 'Infeed_Allocation.json').read_text(encoding='utf-8'))}
        valid = [row.copy() for row in rows if row[0] in items and row[1] in items]
        for row in valid:
            if row[5].startswith('Direct belt support'):
                name = next((n for n in row[:2] if n in allocation), None)
                if name and items[name].Parent().Name() != allocation[name]['frame']:
                    row[4] = 1
        self.link.setCollisionActivePairList([r[4] for r in valid], [items[r[0]] for r in valid],
                                            [items[r[1]] for r in valid], [r[2] for r in valid], [r[3] for r in valid])
        self.link.setCollisionActive(COLLISION_ON)
        return len(valid)

    def _stop_owned(self):
        from robodk.robolink import ITEM_TYPE_PROGRAM, ITEM_TYPE_ROBOT, PROGRAM_RUN_ON_SIMULATOR
        self._ensure_child_stopped()
        if self.active_process is not None and self.active_process.poll() is None:
            self.active_process.terminate()
            self.active_process.wait(timeout=10)
        for obj in self.link.ItemList(ITEM_TYPE_PROGRAM):
            obj.setRunType(PROGRAM_RUN_ON_SIMULATOR)
            if obj.Busy():
                obj.Stop()
        moving_items = self.link.ItemList(ITEM_TYPE_PROGRAM) + self.link.ItemList(ITEM_TYPE_ROBOT)
        for obj in moving_items:
            if obj.Busy():
                obj.Stop()
        deadline = time.monotonic() + 15
        while any(obj.Busy() for obj in moving_items):
            if time.monotonic() > deadline:
                raise TimeoutError('Owned simulator programs did not stop')
            time.sleep(.05)

    def _token_processes(self, token):
        if not token or not all(c in '0123456789abcdef' for c in token) or len(token) != 32:
            raise DispatchRejected('Invalid persisted launch token')
        # No arbitrary process command is executed. Restrict discovery to Python
        # interpreters that contain this unique token and the trusted gate path.
        command = ("@(Get-CimInstance Win32_Process -Filter \"Name='python.exe'\" | "
                   f"Where-Object {{ $_.CommandLine -like '*--launch-token {token}*' -and $_.CommandLine -like '*replay_child.py*' }} | "
                   "Select-Object ProcessId,CommandLine) | ConvertTo-Json -Compress")
        output = subprocess.check_output(['powershell.exe', '-NoProfile', '-Command', command],
            text=True, encoding='utf-8', errors='replace', creationflags=subprocess.CREATE_NO_WINDOW, timeout=15)
        values = json.loads(output) if output.strip() else []
        if isinstance(values, dict):
            values = [values]
        return [identity for row in values if (identity := process_identity(row['ProcessId'])) is not None]

    def _ensure_child_stopped(self):
        """Recover only exact tracked children before ever restoring the scene."""
        if not self.child_marker.exists():
            return
        marker = json.loads(self.child_marker.read_text(encoding='utf-8'))
        if marker.get('state') in ['ENDED', 'ABORTED']:
            return
        running = self._token_processes(marker['token'])
        identities = {row['pid']: row for row in marker.get('child_identities', [])}
        # Do not interpret an omitted CIM command line as proof of process end.
        seen = {row['pid'] for row in running}
        for expected in identities.values():
            if expected['pid'] not in seen and process_identity(expected['pid']) == expected:
                running.append(expected)
        # Invalidate the launch gate first, including the spawn/marker race.
        marker['state'] = 'STOP_REQUESTED'
        atomic_json(self.child_marker, marker)
        for current in running:
            expected = identities.get(current['pid'])
            if expected != current:
                raise DispatchRejected('Unrecorded or changed replay child detected; gated launch canceled, retry reset after it exits')
            terminate_exact_process(expected)
        deadline = time.monotonic() + 10
        while self._token_processes(marker['token']) or any(process_identity(row['pid']) == row for row in identities.values()):
            if time.monotonic() > deadline:
                raise DispatchRejected('Tracked replay child has not ended; scene reset refused')
            time.sleep(.1)
        if self.active_process is not None:
            self.active_process.wait(timeout=10)
        marker.update(state='ENDED', ended_at=time.time(), stop_reason='confirmed_not_running_before_reset')
        atomic_json(self.child_marker, marker)

    def _start_child(self, scope, handle, env, startup):
        token = uuid.uuid4().hex
        runner = self.root / 'src' / 'backends' / 'replay_child.py'
        command = [sys.executable, '-B', '-u', str(runner), '--root', str(self.root),
                   '--scope', scope, '--launch-token', token]
        marker = {'state': 'LAUNCHING', 'token': token, 'scope': scope, 'command': command,
                  'controller_identity': process_identity(os.getpid()), 'child_identities': [], 'created_at': time.time()}
        atomic_json(self.child_marker, marker)
        self.active_process = subprocess.Popen(command, cwd=str(self.project), env=env,
            stdout=handle, stderr=subprocess.STDOUT, startupinfo=startup, creationflags=subprocess.CREATE_NO_WINDOW)
        # The gated child is waiting; collect both the venv redirector and the
        # actual Python interpreter identities before allowing the script to run.
        time.sleep(.15)
        marker['child_identities'] = self._token_processes(token)
        if not marker['child_identities']:
            raise DispatchRejected('Could not register replay child process identity')
        marker['state'] = 'READY'
        atomic_json(self.child_marker, marker)
        return self.active_process

    def _logic_initial(self):
        tracks = json.loads((self.project / 'data' / 'Screw_Infeed_Configuration.json').read_text(encoding='utf-8'))['tracks']
        return {'logical_time_s': 0.0, 'events': [], 'reservations': {}, 'task_status': {},
                'placed': [], 'fastened': [], 'product_complete': False, 'tool_modes': {'RA3': 'MODE_H3_SIMULATED'},
                'inventory': {f"H{t['bit_mm']}": list(t['screws']) for t in tracks},
                'error': None, 'completion_scope': 'INITIAL_SCENE_ONLY'}

    def snapshot(self):
        from robodk.robolink import ITEM_TYPE_ROBOT, ITEM_TYPE_STATION
        objects = []
        for (name, kind, stable_path), obj in sorted(self._items().items()):
            row = {'name': name, 'type': kind, 'stable_path': stable_path}
            if kind != ITEM_TYPE_STATION:
                row.update(parent=[obj.Parent().Name(), obj.Parent().Type()], local_pose=obj.Pose().rows,
                           world_pose=obj.PoseAbs().rows)
            if kind == ITEM_TYPE_ROBOT:
                row.update(joints=obj.Joints().list(), tcp=obj.PoseTool().rows, frame=obj.PoseFrame().rows)
            objects.append(row)
        configs = {str(p.relative_to(self.project)): sha256(p) for p in sorted((self.project / 'config').glob('*')) if p.is_file()}
        configs['data/Integrated_Collision_Map.json'] = sha256(self.project / 'data' / 'Integrated_Collision_Map.json')
        configs['data/Screw_Infeed_Configuration.json'] = sha256(self.project / 'data' / 'Screw_Infeed_Configuration.json')
        return {'objects': objects, 'count': len(objects), 'logical_state': json.loads(self.state_file.read_text(encoding='utf-8')),
                'config_sha256': configs, 'scene_sha256': sha256(self.baseline), 'runmode': self.link.RunMode(),
                'station_parameters': dict(self.link.getParams())}

    def _reopen(self, file):
        from robodk.robolink import ITEM_TYPE_STATION, ITEM_TYPE_PROGRAM, PROGRAM_RUN_ON_SIMULATOR
        self._stop_owned()
        if len(self.link.ItemList(ITEM_TYPE_STATION)) > 1:
            raise DispatchRejected('Owned executor cannot close multiple stations')
        self.link.CloseStation()
        self.link.AddFile(str(file))
        # Never carry Item handles across CloseStation/AddFile.
        self._items()
        for program in self.link.ItemList(ITEM_TYPE_PROGRAM):
            program.setRunType(PROGRAM_RUN_ON_SIMULATOR)
            if program.RunType() != PROGRAM_RUN_ON_SIMULATOR:
                raise DispatchRejected('Native program target must be the simulator')

    def reset(self):
        self._assert_owner()
        if self.link is None:
            self.connect()
        from robodk.robolink import RUNMODE_SIMULATE
        if self.link.RunMode() != RUNMODE_SIMULATE:
            raise DispatchRejected('Cannot reset non-simulation station')
        self._stop_owned()
        shutil.copy2(self.baseline, self.station_path)
        self._reopen(self.station_path)
        pair_count = self._apply_map()
        atomic_json(self.state_file, self._logic_initial())
        # Copied legacy coordinator is reset only as a separate logical store.
        atomic_json(self.project / 'data' / 'live_workcell_state.json', {'zone': 'ZONE_FREE', 'owner': None,
                    'token': None, 'deadline': None, 'queue': [], 'error': None, 'completed': [], 'fastened': [],
                    'product_finished': False, 'events': [], 'conveyor_permit': False})
        self.link.Update()
        collisions = [[a.Name(), b.Name(), i, j] for a, b, i, j in self.link.CollisionPairs()] if self.link.Collisions() else []
        if collisions:
            raise DispatchRejected(f'Reset reports static collisions: {collisions}')
        if self.latch_file.exists():
            self.latch_file.unlink()
        return {'snapshot': self.snapshot(), 'configured_pairs': pair_count, 'static_collisions': collisions}

    def validate_reset(self, repetitions=5):
        if repetitions < 5:
            raise ValueError('At least five consecutive resets are required')
        with self.ownership():
            self.connect()
            initial = self.reset()
            expected = initial['snapshot']
            fingerprint_path = self.root / 'data' / 'reset_initial_fingerprint.json'
            if fingerprint_path.exists():
                differences = compare_snapshots(json.loads(fingerprint_path.read_text(encoding='utf-8')), expected)
                if differences:
                    raise DispatchRejected(f'Initial scene differs from registered fingerprint: {differences}')
            else:
                atomic_json(fingerprint_path, expected)
            pins = self.verify_integrity()
            if not pins.get('initial_fingerprint_sha256'):
                pins['initial_fingerprint_sha256'] = sha256(fingerprint_path)
                atomic_json(self.integrity_file, pins)
            rows = []
            initial_legacy_logic = json.loads((self.project / 'data/live_workcell_state.json').read_text(encoding='utf-8'))
            for i in range(repetitions):
                started = time.perf_counter()
                # Simulate a dirty logical inventory and harmless conveyor joint
                # state. This is Reset testing, not an assembly execution record.
                dirty = self._logic_initial()
                dirty.update(logical_time_s=12.5, events=[{'pending': True}], reservations={'central': 'test'},
                             error='RESET_TEST', placed=['BASE', 'M1'], fastened=['test_screw'],
                             task_status={'BASE': 'COMPLETED'}, product_complete=True, tool_modes={'RA3': 'MODE_H5_SIMULATED'})
                dirty['inventory'] = {name: [] for name in dirty['inventory']}
                atomic_json(self.state_file, dirty)
                atomic_json(self.project / 'data/live_workcell_state.json', {
                    'zone': 'OCCUPIED', 'owner': 'RA3', 'token': 'STALE_RESET_TEST', 'deadline': 999,
                    'queue': ['RA1'], 'error': 'RESET_TEST', 'completed': ['BASE'], 'fastened': ['test_screw'],
                    'product_finished': True, 'events': [{'pending': True}], 'conveyor_permit': True})
                from robodk.robomath import transl
                robot = self._item('RA2_FR5')
                joints = robot.Joints().list()
                joints[0] += .05
                robot.setJoints(joints)
                robot.setPoseTool(transl(0, 0, 1) * robot.PoseTool())
                robot.setPoseFrame(transl(1, 0, 0) * robot.PoseFrame())
                screw = self._item(self._logic_initial()['inventory']['H3'][0])
                screw.setParentStatic(self._item('Central_Fixture_Product_Datum'))
                screw.setPose(transl(1, 0, 0) * screw.Pose())
                self._item('Screw_Infeed_H3_Index').setJoints([1.0])
                for name in ['Conveyor_A_Infeed', 'Conveyor_B_Infeed', 'Conveyor_Output',
                             'Screw_Infeed_H4_Index', 'Screw_Infeed_H5_Index',
                             'H4_Telescopic_Sleeve_CONCEPT', 'H5_Telescopic_Sleeve_CONCEPT']:
                    self._item(name).setJoints([1.0])
                for name in ['RA1_PiPER', 'RA3_PiPER']:
                    arm = self._item(name)
                    arm_joints = arm.Joints().list()
                    arm_joints[0] += .05
                    arm.setJoints(arm_joints)
                self.link.setParam('BIT_MODE_READY', '0')
                self.link.setParam('Bit_Mode_State', 'RESET_TEST_DIRTY')
                self.link.setParam('ASSEMBLY_ZONE_FREE', '0')
                self.link.setParam('PRODUCT_FINISHED', '1')
                self.link.setParam('SPINDLE_RPM', '123')
                self.link.setParam('AXIAL_LOCK_SIMULATED', '0')
                result = self.reset()
                differences = compare_snapshots(expected, result['snapshot'], tolerance=1e-5)
                legacy_differences = compare_snapshots(initial_legacy_logic,
                    json.loads((self.project / 'data/live_workcell_state.json').read_text(encoding='utf-8')))
                differences += ['legacy_logic' + d for d in legacy_differences]
                rows.append({'iteration': i + 1, 'pass': not differences, 'differences': differences,
                             'count': result['snapshot']['count'], 'screws': sum(map(len, result['snapshot']['logical_state']['inventory'].values())),
                             'wall_s': time.perf_counter() - started, 'static_collisions': result['static_collisions']})
                print(f"RESET {i+1}/{repetitions} count={rows[-1]['count']} screws={rows[-1]['screws']} pass={not differences}", flush=True)
            report = {'status': 'PASS' if all(row['pass'] for row in rows) else 'FAILED', 'evidence_level': 'ROBODK_REPLAY_VERIFIED',
                      'scope': 'Initial scene reset only; no full assembly or physical reset trajectory',
                      'RoboDK_version': self.link.Version(), 'api_port': self.PORT, 'float_tolerance': 1e-5,
                      'initial_fingerprint': str(self.root / 'data' / 'reset_initial_fingerprint.json'),
                      'source_scene_sha256': sha256(self.baseline), 'iterations': rows,
                      'collision_map_sha256': sha256(self.project / 'data' / 'Integrated_Collision_Map.json'),
                      'dirty_test_coverage': ['all three arms', 'RA2 TCP/reference', 'six conveyor axes',
                          'H4/H5 sleeves and mode/lock/spindle flags', 'screw parent/pose',
                          'H3/H4/H5 inventory', 'task/placement/fastening/completion state',
                          'pending events/resource leases', 'legacy coordinator owner/token/queue/error'],
                      'limitation': 'Approved map preserved unchanged. Product internal contact/physical grip quality not certified.'}
            atomic_json(self.root / 'reports' / 'Reset_Validation.json', report)
            self.root.joinpath('reports', 'Reset_Report_CN.md').write_text(
                '# Reset 验证\n\n证据等级 ROBODK_REPLAY_VERIFIED，范围仅为初始仿真状态恢复。\n\n'
                f"结果 {report['status']}。连续 {repetitions} 次，场景 {expected['count']} 项，螺钉 26 颗，浮点绝对容差 1e-5。\n\n"
                '原 Reset 拒绝原因是旧 Cell_Reset_State.json 属于历史布局。新后端关闭并重新打开当前场景不可变快照，恢复原碰撞配置并逐次重新解析对象，恢复逻辑事件、库存与预约。未修改旧门禁，也未增加装配动作。\n\n'
                '这验证仿真复位可重复，不表示可以从任意真实装配状态执行机器人复位轨迹。M5/M6、RA3 取钉和完整紧固仍被阻止。\n', encoding='utf-8')
            self.disconnect()
            return report

    def dispatch(self, action, state, expected_revision=None):
        """Production actions fail closed until exact current registry proof exists.

        This query does not connect to RoboDK. Scope demonstrations can be invoked
        through replay_scope but are not substitutes for production task dispatch.
        """
        if self.latch_file.exists():
            raise DispatchRejected('Executor error latch requires explicit reset')
        if expected_revision is not None and getattr(state, 'revision', None) != expected_revision:
            raise DispatchRejected('State changed after action selection')
        status = action.get('verification_status') if isinstance(action, dict) else getattr(action, 'verification_status', None)
        if status != 'VERIFIED_EXECUTABLE':
            raise DispatchRejected('Production action lacks VERIFIED_EXECUTABLE path evidence')
        # V1 has no complete macro certified against this new initial state.
        raise DispatchRejected('No production macro is registered for full assembly execution; use explicit verified scope replay')

    def replay_scope(self, scope='right_infeed_130', timeout_s=600):
        if scope not in self.SCOPES:
            raise DispatchRejected(f'Unregistered replay scope: {scope}')
        if self.latch_file.exists():
            raise DispatchRejected('Prior replay stopped with error; run validate --scope reset before retry')
        with self.ownership():
            self.connect()
            initial = self.reset()['snapshot']
            pins = self.verify_integrity()
            fingerprint_path = self.root / 'data' / 'reset_initial_fingerprint.json'
            if not pins.get('initial_fingerprint_sha256') or not fingerprint_path.is_file():
                raise DispatchRejected('Run five-reset validation before any scoped replay')
            differences = compare_snapshots(json.loads(fingerprint_path.read_text(encoding='utf-8')), initial)
            if differences:
                raise DispatchRejected(f'Start state does not match path evidence: {differences}')
            script, output, success_status, completed_scene = self.SCOPES[scope]
            script_path = self.project / 'scripts' / script
            result_path = self.project / 'data' / output
            run_stamp = str(time.time_ns())
            log = self.root / 'reports' / f'RoboDK_{scope}_{run_stamp}.log'
            started = time.perf_counter()
            try:
                self.disconnect()
                env = dict(os.environ, PYTHONDONTWRITEBYTECODE='1', PYTHONUTF8='1', PYTHONIOENCODING='utf-8')
                startup = subprocess.STARTUPINFO()
                startup.dwFlags |= subprocess.STARTF_USESHOWWINDOW
                startup.wShowWindow = 0
                with log.open('w', encoding='utf-8') as handle:
                    self._start_child(scope, handle, env, startup)
                    self.active_process.wait(timeout=timeout_s)
                if self.active_process.returncode != 0:
                    raise DispatchRejected(f'Replay wrapper exit={self.active_process.returncode}; inspect {log}')
                result = json.loads(result_path.read_text(encoding='utf-8'))
                if result.get('status') != success_status:
                    raise DispatchRejected(f'Replay result rejected: {result.get("status")}: {result.get("error")}')
                self.connect()
                self._stop_owned()
                self._reopen(self.project / 'data' / completed_scene)
                # A successful isolated transport is not proof that the resulting
                # scene can safely start the next assembly operation.
                self._apply_map()
                endpoint_contacts = [[a.Name(), b.Name(), i, j] for a, b, i, j in self.link.CollisionPairs()] if self.link.Collisions() else []
                base = self._item('Base Plat')
                post = {'base_parent': base.Parent().Name(), 'base_world': base.PoseAbs().rows,
                        'conveyor_a_mm': self._item('Conveyor_A_Infeed').Joints().list()}
                if scope == 'right_infeed_130':
                    prior = next(row for row in initial['objects'] if row['name'] == 'Base Plat')
                    expected = json.loads(json.dumps(prior['world_pose']))
                    expected[0][3] -= 130.0
                    if post['base_parent'] != prior['parent'][0] or abs(post['conveyor_a_mm'][0] - 130) > 1e-5 or compare_snapshots(expected, post['base_world']):
                        raise DispatchRejected('Infeed completion scene failed postconditions')
                else:
                    from robodk.robomath import Mat
                    final = next(row for row in json.loads((self.project / 'data' / 'Final_CAD_Poses.json').read_text(encoding='utf-8')) if row['name'] == 'Base Plat')
                    expected = (self._item('Central_Fixture_Product_Datum').PoseAbs() * Mat(final['pose'])).rows
                    if post['base_parent'] != 'Central_Fixture_Product_Datum' or compare_snapshots(expected, post['base_world'], tolerance=.001):
                        raise DispatchRejected('Base completion scene failed postconditions')
                restored = self.reset()
                differences = compare_snapshots(initial, restored['snapshot'])
                if differences:
                    raise DispatchRejected(f'After-replay Reset failed: {differences}')
                report = {'status': 'PASS', 'scope': scope, 'evidence_level': 'ROBODK_REPLAY_VERIFIED',
                          'scene_sha256': sha256(self.baseline), 'RoboDK_version': self.link.Version(),
                          'script_sha256': sha256(script_path), 'initial_fingerprint': str(self.root / 'data' / 'reset_initial_fingerprint.json'),
                          'collision_map_sha256': sha256(self.project / 'data' / 'Integrated_Collision_Map.json'),
                          'postconditions': post, 'scope_result': result, 'reset_differences': differences,
                          'endpoint_full_map_contacts': endpoint_contacts,
                          'continuous_dispatch_ready': False,
                          'replay_wall_s': time.perf_counter() - started, 'assembly_makespan_s': None,
                          'product_complete': False, 'log': str(log),
                          'limitation': 'Offline geometric scope only; full assembly, grip force, dynamic payload and fastening quality are unverified'}
                child = json.loads(self.child_marker.read_text(encoding='utf-8'))
                trace_path = self.root / 'reports' / ('Motion_' + child['token'] + '.json')
                if trace_path.is_file():
                    trace = json.loads(trace_path.read_text(encoding='utf-8'))
                    report['timing_trace'] = str(trace_path)
                    report['motion_sim_clock_sum_s'] = trace['motion_sim_clock_sum_s']
                    report['executed_motion_count'] = trace['executed_motion_count']
                report['path_evidence'] = {
                    'initial_fingerprint_sha256': sha256(fingerprint_path),
                    'scene_sha256': sha256(self.baseline),
                    'collision_map_sha256': report['collision_map_sha256'],
                    'script_sha256': report['script_sha256'],
                    'robot_waiting_states': {row['name']: {'joints': row['joints'], 'tcp': row['tcp'], 'frame': row['frame']}
                                             for row in initial['objects'] if row['name'] in ['RA1_PiPER', 'RA2_FR5', 'RA3_PiPER']},
                    'initial_payload': next(row for row in initial['objects'] if row['name'] == 'Base Plat'),
                    'collision_scope': 'Approved original map and original relative-motion scoped partition; no new contact exceptions',
                    'tolerance': 1e-5,
                }
                atomic_json(self.root / 'reports' / f'RoboDK_{scope}_Validation.json', report)
                registry_path = self.root / 'data' / 'scoped_action_registry.json'
                registry = json.loads(registry_path.read_text(encoding='utf-8')) if registry_path.exists() else {
                    'schema_version': 'scoped-replay-v1', 'production_candidate_count': 0,
                    'product_complete_allowed': False, 'actions': {}}
                registry['actions'][scope] = {'action_id': 'SCOPE_A130' if scope == 'right_infeed_130' else 'BASE_GEOMETRY',
                    'name': scope, 'task_id': 'SCOPED_DIAGNOSTIC_ONLY',
                    'robot_id': 'Conveyor_A_Infeed' if scope == 'right_infeed_130' else 'RA2_FR5',
                    'tool_id': None if scope == 'right_infeed_130' else 'RA2_ActualCAD_Gripping_TCP_CANDIDATE',
                    'program_or_callable': 'RoboDKExecutionBackend.replay_scope:' + scope,
                    'preconditions': ['five-reset validation PASS', 'exact pinned initial fingerprint', 'single owner', 'RUNMODE_SIMULATE'],
                    'postconditions': post, 'reserved_resources': ['ENTIRE_OFFLINE_STATION'],
                    'start_state_requirements': report['path_evidence'], 'end_state': 'Initial scene restored after inspecting saved completion scene',
                    'duration_source': 'Replay wall clock recorded separately from process time; assembly_makespan_s NA',
                    'duration_model': None, 'path_evidence': report['path_evidence'],
                    'verification_status': 'VERIFIED_EXECUTABLE', 'product_complete_allowed': False}
                atomic_json(registry_path, registry)
                self.disconnect()
                return report
            except BaseException as exc:
                if self.active_process is not None and self.active_process.poll() is None:
                    self.active_process.terminate()
                    self.active_process.wait(timeout=10)
                error = {'status': 'FAILED_STOPPED', 'scope': scope, 'reason': repr(exc),
                         'product_complete': False, 'assembly_makespan_s': None, 'log': str(log)}
                atomic_json(self.latch_file, error)
                atomic_json(self.root / 'reports' / f'RoboDK_{scope}_Validation.json', error)
                try:
                    if self.link is None:
                        self.connect()
                    self._stop_owned()
                finally:
                    self.disconnect()
                raise
