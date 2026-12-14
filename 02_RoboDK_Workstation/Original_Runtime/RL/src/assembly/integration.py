"""23-action source bindings, honest scoped execution, and full-cycle preflight."""
import ast
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import shutil
import time

from src.backends.robodk_backend import RoboDKExecutionBackend, DispatchRejected, atomic_json, compare_snapshots, sha256
from src.core.task_graph import ReadinessError, TaskGraph
from src.core.action_registry import ActionRegistry
from src.reporting.session_results import SessionResult, write_csv
from .first_feed import FIRST_FEEDS, run_first_feed
from .motion_trace import motion_trace


def read(path):
    return json.loads(Path(path).read_text(encoding='utf-8-sig'))


def binding_specs():
    current = 'Project/integrated_repair/scripts/'
    legacy = 'Project/integrated_repair/legacy_scripts/'
    rows = {}
    for i in range(23):
        rows[i] = {'source_files': [], 'production_callable': None, 'diagnostic_scope': None,
                   'complete_motion_macro': False, 'complete_duration_s': None}
    rows[0].update(source_files=[current + 'validate_fr5_base_transfer.py'], diagnostic_scope='base_transfer',
                   missing='连续执行接口、末态工装接触验收、夹爪动作时长；现有脚本执行后自动复位')
    rows[1].update(source_files=[legacy + 'trial_ra1_support.py', legacy + 'validate_pilot_chain.py'],
                   missing='M1 旧布局采样路径需迁移到当前 TCP/上料位置；旧宏重置并瞬移工件，不能直接调用')
    for i in range(2, 9):
        rows[i].update(source_files=[current + 'robot_controller.py'],
                       missing='当前三机器人工作站缺少该工件的取放、装配、退出运动路径；Validated_Paths.json 为空')
    rows[5]['missing'] += '；M5 固定接口未确认'
    rows[6]['missing'] += '；M6 须等待 M5 接口确认；iso58/59 接收件和联轴器夹紧未确认'
    for i in range(9, 15):
        rows[i].update(source_files=[current + 'screw_tool_controller.py', legacy + 'RA3_Fastening_BLOCKED.py',
                                    'Project/integrated_repair/models/Reference_Runtime/performance_runtime.py'],
                       missing='仅有批头/螺纹辅助及旧多机器人预览；缺当前 RA3 取钉、持钉、进孔、紧固、退刀和完成反馈链')
    rows[15].update(source_files=[current + 'validate_right_infeed_segment.py'], diagnostic_scope='first_feed_15')
    rows[16].update(source_files=[legacy + 'validate_pilot_chain.py'], diagnostic_scope='first_feed_16')
    for i in range(17, 20):
        rows[i].update(source_files=['rl_preparation/scripts/validate_stock_index.py', 'rl_preparation/scripts/check_screw_queue.py'],
                       diagnostic_scope=f'first_feed_{i}')
    for i in range(15, 20):
        rows[i]['missing'] = '首件呈送适配器已实现；后续逐件分度、机械臂取走确认、库存消费和完整供料计时未闭环'
        rows[i]['rl_adapter'] = 'src/assembly/first_feed.py:run_first_feed'
    rows[20].update(source_files=[current + 'validate_finished_with_screws_transfer.py'],
                    missing='已有预摆装成品转运宏；需要接收真实装配末态，不能用预摆 9 件/26 钉代替装配完成')
    rows[21].update(source_files=['rl_preparation/scripts/check_loaded_outfeed.py'],
                    missing='已有预摆成品出料验证；源脚本绑定旧端口，需迁移并从实际 OUTPUT_LOAD 末态交接')
    rows[22].update(missing='事件等待由现有事件调度器处理；不是运动程序，也没有独立常量时长',
                    logical_only=True)
    return rows


def register_bindings(root):
    """Associate audited source roles; never promote verification/duration status."""
    root = Path(root)
    backend = RoboDKExecutionBackend(root)
    specs = binding_specs()
    document = read(root / 'config/actions.yaml')
    for action in document['actions']:
        spec = specs[action['action_id']]
        files = []
        for relative in spec['source_files']:
            path = backend.source / relative
            files.append({'path': relative, 'exists': path.is_file(),
                          'sha256': sha256(path) if path.is_file() else None,
                          'role': 'SOURCE_REFERENCE_NOT_EXECUTION_PERMISSION'})
        action['robodk_binding'] = dict(spec, source_files=files,
            diagnostic_callable='src.assembly.integration:validate_action' if spec['diagnostic_scope'] else None,
            scope_policy='Never substitute scoped validation for a complete production macro')
    document['binding_version'] = 'real-assembly-bindings-v1'
    atomic_json(root / 'config/actions.yaml', document)
    # User explicitly confirmed these process questions are unresolved.
    atomic_json(root / 'data/M5_M6_Interface_Decision.json', {
        'status': 'UNCONFIRMED', 'user_decision': '尚未确认，保留门槛并继续其余接入',
        'gates': ['M5_INTERFACE_GATE', 'M6_INTERFACE_GATE'],
        'unknowns': ['iso58/59 接收件及固定方式', '联轴器夹紧位置和安装顺序', '完整紧固 BOM 和工具/力矩/行程'],
        'production_completion_allowed': False})
    return audit_bindings(root)


def audit_bindings(root):
    root = Path(root)
    b = RoboDKExecutionBackend(root)
    actions = read(root / 'config/actions.yaml')['actions']
    rows, code = [], {}
    for a in actions:
        binding = a.get('robodk_binding', binding_specs()[a['action_id']])
        sources = binding.get('source_files', [])
        paths = [s['path'] if isinstance(s, dict) else s for s in sources]
        missing_files, changed_files = [], []
        for source in sources:
            relative = source['path'] if isinstance(source, dict) else source
            path = b.source / relative
            if not path.is_file():
                missing_files.append(relative)
                continue
            if isinstance(source, dict) and sha256(path) != source['sha256']:
                changed_files.append(relative)
            if relative not in code:
                tree = ast.parse(path.read_text(encoding='utf-8-sig'))
                calls = []
                for n in ast.walk(tree):
                    if isinstance(n, ast.Call):
                        method = n.func.attr if isinstance(n.func, ast.Attribute) else n.func.id if isinstance(n.func, ast.Name) else ''
                        if method in {'MoveJ', 'MoveL', 'MoveJ_Test', 'MoveL_Test', 'setJoints', 'setParentStatic',
                                      'Pause', 'sleep', 'setDO', 'waitDI', 'setSpeed', 'setSpeedJoints'}:
                            calls.append({'line': n.lineno, 'method': method,
                                          'arguments': [ast.unparse(v) for v in n.args],
                                          'execution_status': 'STATIC_SOURCE_ONLY'})
                code[relative] = {'sha256': sha256(path), 'instructions': sorted(calls, key=lambda v: v['line'])}
        rows.append({'action_id': a['action_id'], 'action': a['name'], 'registry_status': a['verification_status'],
                     'diagnostic_scope': binding.get('diagnostic_scope'), 'source_files': '; '.join(paths),
                     'complete_motion_macro': binding.get('complete_motion_macro', False),
                     'production_callable': binding.get('production_callable'), 'complete_duration_s': a['duration_model'].get('duration_s'),
                     'missing': binding.get('missing'), 'missing_files': missing_files, 'changed_files': changed_files,
                     'logical_only': a['action_id'] == 22})
    result = {'generated_at': datetime.now(timezone.utc).isoformat(), 'status': 'BLOCKED', 'actions': rows,
              'action_count': len(rows), 'complete_production_actions': 0,
              'partial_diagnostic_bindings': sum(bool(r['diagnostic_scope']) for r in rows),
              'logical_wait_actions': 1, 'missing_complete_durations': sum(r['complete_duration_s'] is None for r in rows if not r['logical_only']),
              'product_complete': False, 'assembly_makespan_s': None,
              'validated_path_count': len(read(b.project / 'data/Validated_Paths.json')),
              'm5_m6_decision': read(root / 'data/M5_M6_Interface_Decision.json')}
    atomic_json(root / 'reports/Real_Action_Bindings.json', result)
    atomic_json(root / 'reports/Extracted_Motion_And_Tool_Instructions.json', code)
    write_csv(root / 'reports/23动作接通表.csv', list(rows[0]), rows)
    return result


def validate_action(root, action_id):
    """Explicit diagnostic route selected through the 23-action registry."""
    root = Path(root)
    actions = read(root / 'config/actions.yaml')['actions']
    if type(action_id) is not int or action_id not in range(len(actions)):
        raise DispatchRejected('Unknown stable action ID')
    action = actions[action_id]
    expected_scope = binding_specs()[action_id]['diagnostic_scope']
    if not expected_scope or ActionRegistry(actions).diagnostic_scope(action_id) != expected_scope:
        raise DispatchRejected('Action has no approved diagnostic adapter; source references are not executable permissions')
    for source in action['robodk_binding']['source_files']:
        b = RoboDKExecutionBackend(root)
        if not source['exists'] or sha256(b.source / source['path']) != source['sha256']:
            raise DispatchRejected('Bound source changed; review and revalidate: ' + source['path'])
    if action_id == 0:
        report = RoboDKExecutionBackend(root).replay_scope('base_transfer')
        return dict(report, action_id=action_id, action='BASE', complete_production_action=False)
    if action_id not in FIRST_FEEDS:
        raise DispatchRejected('No current-layout first-feed implementation')
    b = RoboDKExecutionBackend(root)
    stamp = time.time_ns()
    trace_path = root / 'reports' / f'Motion_feed_{action_id}_{stamp}.json'
    with b.ownership():
        try:
            b.connect()
            initial = b.reset()['snapshot']
            with motion_trace(trace_path, expected_scope):
                report = run_first_feed(b, action_id)
            # Inspect the live endpoint BEFORE Reset, including all stock and
            # robot/logic state; this is not a reload of a staged finished product.
            endpoint = b.snapshot()
            if compare_snapshots(initial['logical_state'], endpoint['logical_state']):
                raise DispatchRejected('First feed consumed inventory or changed assembly completion')
            for before in initial['objects']:
                if before['name'] in {'RA1_PiPER', 'RA2_FR5', 'RA3_PiPER'}:
                    after = next(o for o in endpoint['objects'] if o['stable_path'] == before['stable_path'])
                    if compare_snapshots(before, after):
                        raise DispatchRejected('Feed unexpectedly moved a waiting robot')
            report['endpoint_snapshot'] = endpoint
            report['reset_differences'] = compare_snapshots(initial, b.reset()['snapshot'])
            if report['reset_differences']:
                raise DispatchRejected('Reset did not restore the whole initial state')
            trace = read(trace_path)
            report.update(timing_trace=str(trace_path), motion_sim_clock_sum_s=trace['motion_sim_clock_sum_s'],
                          executed_motion_count=trace['executed_motion_count'], complete_production_action=False,
                          scene_sha256=sha256(b.baseline), adapter_sha256=sha256(root / 'src/assembly/first_feed.py'),
                          collision_map_sha256=sha256(b.project / 'data/Integrated_Collision_Map.json'))
            atomic_json(root / 'reports' / f'Action_{action_id}_First_Feed.json', report)
            return report
        except BaseException as exc:
            atomic_json(b.latch_file, {'reason': repr(exc), 'scope': expected_scope, 'product_complete': False})
            raise
        finally:
            b.disconnect()


def recorded_check(root, label, callback):
    """All real-station sessions share the existing training-results index."""
    root = Path(root)
    session = SessionResult(root, scenario='assembly_v1', evidence_level='ROBODK_REPLAY_VERIFIED')
    with session.recording():
        print('真实工作站检查：' + label + '。未启动 DQN/PPO。', flush=True)
        result = callback()
        atomic_json(session.folder / '真实装配验证.json', result)
        trace = result.get('timing_trace')
        if trace:
            shutil.copy2(trace, session.folder / '运动与工具记录.json')
        session.finish('not_started' if result.get('status') == 'BLOCKED' else 'failed' if result.get('status') == 'FAILED' else 'completed',
                       reason=label + '；仅验证报告所述范围；完整产品装配时间 NA')
        result['result_folder'] = str(session.folder)
        return result


def validate_interfaces(root):
    """Each partial action has its own session and exact Reset boundaries."""
    results = []
    for i in [0, 15, 16, 17, 18, 19]:
        try:
            report = recorded_check(root, f'动作 {i} 局部接口', lambda: validate_action(root, i))
            results.append({'action_id': i, 'status': report['status'], 'scope': report.get('scope'),
                            'result_folder': report['result_folder'],
                            'motion_sim_clock_sum_s': report.get('motion_sim_clock_sum_s'),
                            'complete_production_action': False})
        except Exception as exc:
            results.append({'action_id': i, 'status': 'FAILED', 'error': repr(exc)})
            # Do not auto-clear a failure latch and continue executing motions.
            break
    result = {'status': 'PASS' if len(results) == 6 and all(r['status'] == 'PASS' for r in results) else 'FAILED',
              'scope': 'SIX_PARTIAL_INTERFACES_ONLY', 'results': results, 'complete_production_actions': 0,
              'product_complete': False, 'assembly_makespan_s': None}
    atomic_json(Path(root) / 'reports/Real_Interface_Validation.json', result)
    return result


def baseline_preflight(root):
    """A rule sequence is reviewable; no unimplemented action is simulated as done."""
    root = Path(root)
    audit = audit_bindings(root)
    graph = TaskGraph(read(root / 'config/tasks.yaml')['tasks'])
    # This is a requested operation plan, not a record of completed operations.
    # Each feeder request is parameterized; repeating a supply action does not
    # mean that stock was picked or that a whole lane has been consumed.
    actions = read(root / 'config/actions.yaml')['actions']
    plan = []
    placement_feeds = {'BASE': 15, 'M1': 16, 'M2': 15, 'M3': 16, 'M4': 15,
                       'M5': 16, 'M6': 16, 'M7': 15, 'M8': 16}
    for task_id in graph.order:
        if task_id.startswith('SUPPLY_'):
            continue
        if task_id.endswith('_GATE'):
            plan.append({'kind': 'process_gate', 'task_id': task_id, 'state': graph.tasks[task_id]['gate_state']})
            continue
        for action in (a for a in actions if a['task_id'] == task_id and a['action_id'] != 22):
            if task_id in placement_feeds:
                plan.append({'kind': 'requested_feed', 'action_id': placement_feeds[task_id], 'for_task': task_id})
            handshakes = []
            if action.get('screws'):
                for screw in action['screws']:
                    size = {'M1_FASTEN': 18, 'M2_FASTEN': 19, 'M3_FASTEN': 18,
                            'M4_FASTEN': 17, 'M7_FASTEN': 18, 'M8_FASTEN': 18}[task_id]
                    handshakes.append({'sequence': 'feed -> pickup_ack -> fasten -> retreat',
                                       'feed_action_id': size, 'screw': screw, 'implemented': False})
            plan.append({'kind': 'complete_macro_required', 'action_id': action['action_id'], 'task_id': task_id,
                         'required_internal_handshakes': handshakes})
    reasons = [f"{r['action']}: {r['missing']}" for r in audit['actions'] if not r['logical_only']]
    result = {'status': 'BLOCKED', 'backend': 'robodk', 'policy': 'rule_based',
              'scope': 'FULL_ASSEMBLY_PREFLIGHT', 'dependency_order': graph.order, 'requested_operation_plan': plan,
              'blockers': reasons, 'actual_execution_started': False, 'completed_actions': [],
              'product_complete': False, 'assembly_makespan_s': None,
              'required_next_step': 'Implement and individually validate complete macros before full-cycle baseline execution.'}
    atomic_json(root / 'reports/Rule_Based_RoboDK_Preflight.json', result)
    return result


def require_full_baseline(root):
    """Training has no path that turns a partial replay into full-cycle approval."""
    root = Path(root)
    path = root / 'data/Full_Assembly_Baseline_Validated.json'
    if not path.is_file():
        raise ReadinessError('真实装配训练被阻止：尚无完整 RoboDK Rule-Based 装配及完整产品模拟时间。')
    proof = read(path)
    config = {n: sha256(root / 'config' / n) for n in ('actions.yaml', 'tasks.yaml', 'environment.yaml', 'resources.yaml')}
    required = read(root / 'config/environment.yaml')
    valid = (proof.get('status') == 'PASS' and proof.get('scope') == 'FULL_ASSEMBLY' and
             proof.get('backend') == 'robodk' and proof.get('product_complete') is True and
             proof.get('config_sha256') == config and proof.get('scene_sha256') == sha256(RoboDKExecutionBackend(root).baseline) and
             proof.get('required_action_ids') == required['required_action_ids'] and
             proof.get('required_screws') == required['required_screws'] and
             proof.get('m5_m6_interfaces_confirmed') is True and
             type(proof.get('assembly_makespan_s')) in (int, float) and
             math.isfinite(proof['assembly_makespan_s']) and proof['assembly_makespan_s'] > 0)
    if not valid:
        raise ReadinessError('完整装配基准证据缺失、范围不符或已过期；不得训练。')
    return proof
