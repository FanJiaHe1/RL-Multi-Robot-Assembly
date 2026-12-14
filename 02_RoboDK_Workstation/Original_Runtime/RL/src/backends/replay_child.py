"""Gated subprocess entry for the two fixed offline replay scopes only.

The parent persists the launch identity before releasing this child. If the
controller dies in the launch window, this process exits without running a scope.
"""
import argparse
import json
from pathlib import Path
import runpy
import sys
import time


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--root', required=True)
    parser.add_argument('--scope', choices=['right_infeed_130', 'base_transfer'], required=True)
    parser.add_argument('--launch-token', required=True)
    args = parser.parse_args()
    root = Path(args.root).resolve()
    sys.path.insert(0, str(root))
    from src.backends.robodk_backend import process_identity
    marker_path = root / 'working_stations' / 'active_child.json'
    deadline = time.monotonic() + 30
    while time.monotonic() < deadline:
        marker = json.loads(marker_path.read_text(encoding='utf-8'))
        if marker.get('token') != args.launch_token or marker.get('scope') != args.scope:
            raise RuntimeError('Launch identity no longer belongs to this child')
        controller = marker['controller_identity']
        if process_identity(controller['pid']) != controller:
            raise RuntimeError('Controller disappeared before launch authorization')
        if marker['state'] == 'READY':
            break
        if marker['state'] != 'LAUNCHING':
            raise RuntimeError('Launch was canceled before execution')
        time.sleep(.05)
    else:
        raise TimeoutError('Controller did not release gated replay child')
    scripts = {'right_infeed_130': 'validate_right_infeed_segment.py',
               'base_transfer': 'validate_fr5_base_transfer.py'}
    script = root / 'working_stations' / 'replay' / 'Project' / 'integrated_repair' / 'scripts' / scripts[args.scope]
    sys.dont_write_bytecode = True
    sys.path.insert(0, str(script.parent))
    sys.argv = [str(script)]
    from src.assembly.motion_trace import motion_trace
    trace = root / 'reports' / ('Motion_' + args.launch_token + '.json')
    with motion_trace(trace, args.scope):
        runpy.run_path(str(script), run_name='__main__')


if __name__ == '__main__':
    main()
