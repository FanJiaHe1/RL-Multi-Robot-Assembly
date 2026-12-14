import json
from pathlib import Path
import subprocess
import os
import sys
import time
import uuid
import shutil
import tempfile
import unittest
from unittest.mock import patch

from src.backends.robodk_backend import (
    RoboDKExecutionBackend, DispatchRejected, compare_snapshots, atomic_json, sha256, process_identity,
)


class RoboDKGuardsTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)
        self.backend = RoboDKExecutionBackend(self.root)

    def tearDown(self):
        self.tmp.cleanup()

    def test_unverified_action_never_opens_api(self):
        with patch.object(self.backend, 'connect') as connect:
            for status in ['BLOCKED', 'MODEL_ONLY', 'IMPLEMENTED_NOT_VERIFIED', 'NOT_IMPLEMENTED']:
                with self.assertRaises(DispatchRejected):
                    self.backend.dispatch({'verification_status': status}, {})
            connect.assert_not_called()

    def test_json_status_alone_cannot_authorize_robot(self):
        with patch.object(self.backend, 'connect') as connect:
            with self.assertRaisesRegex(DispatchRejected, 'No production macro'):
                self.backend.dispatch({'verification_status': 'VERIFIED_EXECUTABLE'}, {})
            connect.assert_not_called()

    def test_stale_state_is_rechecked(self):
        class State:
            revision = 2
        with self.assertRaisesRegex(DispatchRejected, 'State changed'):
            self.backend.dispatch({}, State(), expected_revision=1)

    def test_unknown_scope_cannot_invoke_script(self):
        with patch.object(self.backend, 'connect') as connect:
            with self.assertRaises(DispatchRejected):
                self.backend.replay_scope('../../arbitrary.py')
            connect.assert_not_called()

    def test_float_comparison_and_object_count(self):
        a = {'pose': [1.0, 0.0], 'inventory': ['a', 'b']}
        self.assertEqual(compare_snapshots(a, {'pose': [1.000001, 0.0], 'inventory': ['a', 'b']}), [])
        self.assertTrue(compare_snapshots(a, {'pose': [1.01, 0.0], 'inventory': ['a', 'b']}))
        self.assertTrue(compare_snapshots(a, {'pose': [1., 0.], 'inventory': ['a']}))

    def test_missing_ownership_rejected(self):
        with self.assertRaises(DispatchRejected):
            self.backend.prepare()

    def test_single_owner_lock(self):
        other = RoboDKExecutionBackend(self.root)
        with self.backend.ownership():
            with self.assertRaises(DispatchRejected):
                with other.ownership():
                    pass

    def test_error_latch_stops_dispatch(self):
        atomic_json(self.backend.latch_file, {'reason': 'disconnected'})
        with self.assertRaisesRegex(DispatchRejected, 'error latch'):
            self.backend.dispatch({}, {})

    def test_copied_script_tamper_denied(self):
        backend = self.backend
        backend.project.joinpath('scripts').mkdir(parents=True)
        backend.baseline.parent.mkdir(parents=True)
        backend.baseline.write_bytes(b'baseline')
        script = backend.project / 'scripts' / 'allowed.py'
        script.write_bytes(b'approved')
        atomic_json(backend.integrity_file, {'scene_sha256': sha256(backend.baseline),
                    'protected_files': {'scripts/allowed.py': sha256(script)}})
        backend.verify_integrity()
        script.write_bytes(b'changed')
        with self.assertRaisesRegex(DispatchRejected, 'input changed'):
            backend.verify_integrity()

    def test_scene_tamper_denied(self):
        backend = self.backend
        backend.baseline.parent.mkdir(parents=True)
        backend.baseline.write_bytes(b'baseline')
        atomic_json(backend.integrity_file, {'scene_sha256': sha256(backend.baseline), 'protected_files': {}})
        backend.baseline.write_bytes(b'changed')
        with self.assertRaisesRegex(DispatchRejected, 'Immutable scene'):
            backend.verify_integrity()

    def test_nonlocal_paths_config_denied(self):
        self.root.joinpath('config').mkdir()
        self.root.joinpath('config', 'paths.yaml').write_text('robodk_host: 192.168.1.2\noffline_only: true\n', encoding='utf-8')
        with self.assertRaisesRegex(DispatchRejected, 'loopback'):
            RoboDKExecutionBackend(self.root)

    def test_prior_exact_child_is_reaped_before_reset(self):
        identity = {'pid': 1234, 'created_filetime': 999, 'image': 'known_python.exe'}
        atomic_json(self.backend.child_marker, {'state': 'READY', 'token': 'a' * 32,
                    'child_identities': [identity]})
        with patch.object(self.backend, '_token_processes', side_effect=[[identity], []]), \
             patch('src.backends.robodk_backend.terminate_exact_process') as terminate:
            self.backend._ensure_child_stopped()
            terminate.assert_called_once_with(identity)
        self.assertEqual(json.loads(self.backend.child_marker.read_text(encoding='utf-8'))['state'], 'ENDED')

    def test_reused_pid_is_not_killed_and_blocks_reset(self):
        original = {'pid': 1234, 'created_filetime': 999, 'image': 'known_python.exe'}
        reused = dict(original, created_filetime=12345)
        atomic_json(self.backend.child_marker, {'state': 'READY', 'token': 'a' * 32,
                    'child_identities': [original]})
        with patch.object(self.backend, '_token_processes', return_value=[reused]), \
             patch('src.backends.robodk_backend.terminate_exact_process') as terminate:
            with self.assertRaisesRegex(DispatchRejected, 'Unrecorded or changed'):
                self.backend._ensure_child_stopped()
            terminate.assert_not_called()
        self.assertEqual(json.loads(self.backend.child_marker.read_text(encoding='utf-8'))['state'], 'STOP_REQUESTED')

    @unittest.skipUnless(os.name == 'nt', 'Windows process identity integration')
    def test_actual_gated_orphan_recovery_without_simulator(self):
        """A new backend reaps a real child; the gate never releases motion."""
        backend = self.backend
        project = Path(__file__).resolve().parents[1]
        runner = self.root / 'src' / 'backends' / 'replay_child.py'
        runner.parent.mkdir(parents=True)
        shutil.copy2(project / 'src' / 'backends' / runner.name, runner)
        token = uuid.uuid4().hex
        marker = {'state': 'LAUNCHING', 'scope': 'right_infeed_130', 'token': token,
                  'controller_identity': process_identity(os.getpid()), 'child_identities': []}
        atomic_json(backend.child_marker, marker)
        env = dict(os.environ, PYTHONPATH=str(project), PYTHONUTF8='1')
        proc = subprocess.Popen([sys.executable, '-B', str(runner), '--root', str(self.root),
                                 '--scope', 'right_infeed_130', '--launch-token', token],
                                env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                creationflags=subprocess.CREATE_NO_WINDOW)
        try:
            time.sleep(.15)
            marker['child_identities'] = backend._token_processes(token)
            self.assertTrue(marker['child_identities'])
            atomic_json(backend.child_marker, marker)
            fresh_backend = RoboDKExecutionBackend(self.root)
            self.assertIsNone(fresh_backend.active_process)
            fresh_backend._ensure_child_stopped()
            proc.wait(timeout=10)
            self.assertFalse(fresh_backend._token_processes(token))
            self.assertEqual(json.loads(backend.child_marker.read_text(encoding='utf-8'))['state'], 'ENDED')
        finally:
            if proc.poll() is None:
                proc.terminate()
                proc.wait(timeout=10)

    def test_timeout_stops_process_and_records_failure(self):
        backend = self.backend
        backend.project.joinpath('scripts').mkdir(parents=True)
        self.root.joinpath('reports').mkdir()
        class Process:
            returncode = None
            stopped = False
            def wait(self, timeout):
                if not self.stopped:
                    raise subprocess.TimeoutExpired('offline scope', timeout)
                self.returncode = -1
            def poll(self):
                return self.returncode
            def terminate(self):
                self.stopped = True
        process = Process()
        def connected():
            backend.link = object()
        def started(*args):
            backend.active_process = process
        with patch.object(backend, 'connect', side_effect=connected), \
             patch.object(backend, 'reset', return_value={'snapshot': {}}), \
             patch.object(backend, 'verify_integrity', return_value={'initial_fingerprint_sha256': 'test'}), \
             patch.object(backend, 'disconnect'), \
             patch.object(backend, '_stop_owned') as stop, \
             patch.object(backend, '_start_child', side_effect=started):
            atomic_json(self.root / 'data' / 'reset_initial_fingerprint.json', {})
            with self.assertRaises(subprocess.TimeoutExpired):
                backend.replay_scope('right_infeed_130', timeout_s=.1)
            self.assertTrue(process.stopped)
            stop.assert_called()
        report = json.loads(backend.latch_file.read_text(encoding='utf-8'))
        self.assertEqual(report['status'], 'FAILED_STOPPED')
        self.assertFalse(report['product_complete'])
        self.assertIsNone(report['assembly_makespan_s'])


if __name__ == '__main__':
    unittest.main()
