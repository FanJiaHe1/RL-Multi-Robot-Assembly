"""Observe API calls without changing their targets, speeds or collision checks."""
from contextlib import contextmanager
from datetime import datetime, timezone
import time

from src.backends.robodk_backend import atomic_json


def plain(value):
    if hasattr(value, 'rows'):
        return value.rows
    if hasattr(value, 'Name') and hasattr(value, 'item'):
        return {'item': value.Name()}
    if hasattr(value, 'tolist'):
        return value.tolist()
    if isinstance(value, (list, tuple)):
        return [plain(v) for v in value]
    if isinstance(value, dict):
        return {k: plain(v) for k, v in value.items()}
    return value


@contextmanager
def motion_trace(path, scope):
    """Blocking Move clocks are diagnostic elapsed times, not calibrated cycle times.

    setJoints / setParentStatic are instantaneous geometry operations. Their API
    wall time is explicitly NOT a gripper, screw driving or settling duration.
    """
    from robodk.robolink import Item
    records, speeds, originals = [], {}, {}
    report = {'scope': scope, 'started_at': datetime.now(timezone.utc).isoformat(),
              'evidence_level': 'ROBODK_API_TRACE', 'records': records,
              'complete_macro_duration_s': None, 'assembly_makespan_s': None,
              'clock_limit': 'SimulationTime delta includes API/IPC and simulator scheduling; not a complete process cycle.'}

    def wrap(method, original):
        def called(obj, *args, **kwargs):
            row = {'index': len(records), 'item': obj.Name(), 'instruction': method,
                   'arguments': plain(args), 'keywords': plain(kwargs), 'status': 'STARTED',
                   'process_duration_s': None}
            records.append(row)
            key = obj.item
            if method == 'setSpeed':
                previous = speeds.setdefault(key, [None] * 4)
                names = ['speed_linear', 'speed_joints', 'accel_linear', 'accel_joints']
                for i, name in enumerate(names):
                    value = args[i] if i < len(args) else kwargs.get(name, -1)
                    if value > 0:
                        previous[i] = value
            elif method == 'setSpeedJoints':
                speeds.setdefault(key, [None] * 4)[1] = args[0] if args else kwargs.get('speed_joints')
            motion = method in {'MoveJ', 'MoveL'}
            if motion:
                row.update(start_joints=obj.Joints().list(), tcp=obj.PoseTool().rows,
                           frame=obj.PoseFrame().rows, speed_and_acceleration=speeds.get(key, [None] * 4),
                           simulation_ratio=obj.link.SimulationSpeed(), sim_start_s=obj.link.SimulationTime())
            elif method in {'setJoints', 'setParent', 'setParentStatic', 'setPose', 'setPoseAbs'}:
                row['category'] = 'GEOMETRY_OR_TOOL_STATE_NOT_TIMED_MOTION'
            elif method == 'Pause':
                value = args[0] if args else kwargs.get('time_ms', -1)
                row['commanded_wait_s'] = value / 1000 if value >= 0 else None
            started = time.perf_counter()
            try:
                value = original(obj, *args, **kwargs)
                row['status'] = 'RETURNED'
                return value
            except BaseException as exc:
                row.update(status='ERROR', error=repr(exc))
                raise
            finally:
                row['api_wall_s'] = time.perf_counter() - started
                if motion and row['status'] == 'RETURNED':
                    row['sim_end_s'] = obj.link.SimulationTime()
                    row['sim_clock_elapsed_s'] = row['sim_end_s'] - row['sim_start_s']
                    row['end_joints'] = obj.Joints().list()
        return called

    methods = ('MoveJ', 'MoveL', 'setSpeed', 'setSpeedJoints', 'setJoints',
               'setParent', 'setParentStatic', 'Pause', 'setDO', 'waitDI')
    try:
        for method in methods:
            originals[method] = getattr(Item, method)
            setattr(Item, method, wrap(method, originals[method]))
        yield report
        report['status'] = 'RECORDED'
    except BaseException as exc:
        report.update(status='INTERRUPTED_OR_FAILED', error=repr(exc))
        raise
    finally:
        for method, original in originals.items():
            setattr(Item, method, original)
        moves = [v for v in records if v['instruction'] in {'MoveJ', 'MoveL'} and v['status'] == 'RETURNED']
        report['executed_motion_count'] = len(moves)
        report['motion_sim_clock_sum_s'] = sum(v['sim_clock_elapsed_s'] for v in moves) if moves else None
        report['ended_at'] = datetime.now(timezone.utc).isoformat()
        atomic_json(path, report)
