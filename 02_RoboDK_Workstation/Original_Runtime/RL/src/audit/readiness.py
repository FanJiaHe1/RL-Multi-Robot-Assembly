"""Evidence-aware readiness reports, never equating candidate entries with execution."""
from __future__ import annotations
from pathlib import Path
from collections import Counter
from datetime import datetime, timezone
import csv
import hashlib
import importlib.metadata
import json
import platform
import sys
import yaml


ASSEMBLY_CHECKLIST = '真实装配待完成清单.csv'
ASSEMBLY_BLOCKERS = (
    'BASE 尚需接入完整动作库，M1–M8 取放和退出路径尚未验收。',
    'RA3 取钉、批头锁定及 26 颗螺钉的紧固反馈尚未串联验证。',
    'M5/M6 固定接口和安装条件待确认。',
    '完整动作、工具切换和等待时长待测。',
    '供料交接、共享区互锁与完整装配出料反馈待联调。',
)


def assembly_error(root):
    """Use the same preflight as the model training entry point."""
    from src.envs.assembly_env import AssemblyEnv
    try:
        with AssemblyEnv(scenario='assembly_v1', root=root):
            pass
    except Exception as error:
        return error
    return None


def read_json(path, default=None):
    return json.loads(path.read_text(encoding='utf-8-sig')) if path.exists() else default


def read_yaml(path, default=None):
    return yaml.safe_load(path.read_text(encoding='utf-8-sig')) if path.exists() else default


def file_hash(path):
    h = hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda: f.read(1024 * 1024), b''):
            h.update(block)
    return h.hexdigest()


def configured_paths(root):
    raw = read_yaml(root / 'config/paths.yaml', {})
    paths = {}
    for key in ['source_root', 'source_station', 'source_launcher', 'source_snapshot', 'working_stations', 'runs', 'reports', 'robodk_executable']:
        path = Path(raw[key])
        paths[key] = path.resolve() if path.is_absolute() else (root / path).resolve()
    return raw, paths


def doctor(root):
    raw, paths = configured_paths(root)
    packages = {}
    for name in ['torch', 'numpy', 'gymnasium', 'stable-baselines3', 'sb3-contrib', 'robodk', 'PyYAML', 'tensorboard', 'pytest']:
        try:
            packages[name] = importlib.metadata.version(name)
        except importlib.metadata.PackageNotFoundError:
            packages[name] = 'MISSING'
    import torch
    imports = {}
    for module in ['gymnasium', 'stable_baselines3', 'sb3_contrib', 'robodk.robolink']:
        try:
            __import__(module)
            imports[module] = 'PASS'
        except Exception as exc:
            imports[module] = f'FAIL: {exc}'
    result = {'evidence_level': 'SOFTWARE_TEST', 'scope': 'dependency and read-only path inspection',
              'checked_at': datetime.now(timezone.utc).isoformat(), 'python': sys.version,
              'executable': sys.executable, 'platform': platform.platform(), 'packages': packages,
              'imports': imports, 'device': 'cpu', 'cuda_available': torch.cuda.is_available(),
              'paths': {k: {'path': str(v), 'exists': v.exists()} for k, v in paths.items()},
              'offline_host': raw.get('robodk_host'), 'offline_port': raw.get('robodk_port')}
    result['passed'] = all(v != 'MISSING' for v in packages.values()) and all(v == 'PASS' for v in imports.values()) and all(paths[k].exists() for k in ['source_root', 'source_station', 'source_launcher', 'robodk_executable'])
    (root / 'reports').mkdir(exist_ok=True)
    (root / 'reports/Doctor.json').write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf-8')
    audit(root, verify_source=False)
    return result


def audit(root, verify_source=False):
    _, paths = configured_paths(root)
    source = paths['source_root']
    snapshot = paths['source_snapshot']
    provenance = read_json(snapshot / 'provenance.json', {})
    original = read_json(snapshot / 'rl_preparation/models/Assembly_Task_Graph.json', {})
    action_doc = read_yaml(root / 'config/actions.yaml', {}) or {}
    actions = action_doc if isinstance(action_doc, list) else action_doc.get('actions', [])
    statuses = Counter(a.get('verification_status', 'NOT_IMPLEMENTED') for a in actions)
    source_ok = source.exists() and paths['source_station'].exists() and paths['source_launcher'].exists()
    mapping_issues = []
    try:
        from src.envs.assembly_env import load_scenario
        from src.core.state_mapping import validate_initial_mapping
        scenario = load_scenario('assembly_v1', root)
        fingerprint = read_json(root / 'data/reset_initial_fingerprint.json', {})
        mapping_issues = validate_initial_mapping(scenario, fingerprint) if fingerprint else ['Reset fingerprint not yet captured']
    except Exception as exc:
        mapping_issues = [str(exc)]
    source_ok = source_ok and not mapping_issues
    if verify_source:
        from scripts.snapshot_source import verify
        integrity = verify()
        source_ok = source_ok and integrity['unchanged']
    else:
        integrity = read_json(root / 'reports/Source_Integrity.json', {})
    if paths['source_station'].exists():
        source_ok = source_ok and file_hash(paths['source_station']) == provenance.get('rdk_sha256')
    reset_files = sorted((root / 'reports').glob('Reset*.json'))
    reset_results = [read_json(p, {}) for p in reset_files]
    reset_ok = any(r.get('status') == 'PASS' and len(r.get('iterations', [])) >= 5
                   and all(row.get('pass') and row.get('count') == 167 and row.get('screws') == 26 for row in r['iterations'])
                   and r.get('source_scene_sha256') == provenance.get('rdk_sha256') for r in reset_results)
    dag_error = None
    try:
        tasks = original['tasks']
        deps = {t['id']: t.get('predecessors', []) for t in tasks}
        visiting, done = set(), set()
        def visit(node):
            if node in visiting:
                raise ValueError('Cycle: ' + node)
            if node not in deps:
                raise ValueError('Missing predecessor: ' + node)
            if node in done:
                return
            visiting.add(node)
            for dep in deps[node]:
                visit(dep)
            visiting.remove(node)
            done.add(node)
        for node in deps:
            visit(node)
        from src.core.task_graph import TaskGraph
        TaskGraph(read_yaml(root / 'config/tasks.yaml', {})['tasks'])
    except Exception as exc:
        dag_error = str(exc)
    gates = [
        {'gate': 'G1', 'status': 'PASS' if source_ok else 'BLOCKED', 'detail': '来源路径、源 RDK 哈希与最新螺钉供料审查匹配。对象映射使用名称/类型/层级，句柄每次重开重新解析。' + (' 映射问题 ' + str(mapping_issues) if mapping_issues else ' 初始 H3 工具/输送/库存映射已与当前指纹核对。')},
        {'gate': 'G2', 'status': 'PASS_SCOPED' if reset_ok else 'PENDING', 'detail': '独立模拟器基线重开复位和五次指纹比较。仅离线场景状态恢复，不代表真实机械臂反向安全运动。'},
        {'gate': 'G3', 'status': 'PASS_WITH_BLOCKED_GATES' if dag_error is None else 'BLOCKED', 'detail': dag_error or '源 DAG 无环。M5/M6 固定接口待确认门槛保留，紧固批次保守依赖需工程确认。'},
        {'gate': 'G4', 'status': 'BLOCKED', 'detail': '23 个候选槽位不代表 23 个可执行宏动作。全放置、RA3 取钉/紧固、连续补料缺少完整绑定路径。局部回放单独登记。'},
        {'gate': 'G5', 'status': 'BLOCKED', 'detail': '局部 Move 估时、仿真时钟、脚本墙钟分别保存。全工序工具/等待/转换时间缺失，禁止默认为零。'},
        {'gate': 'G6', 'status': 'BLOCKED', 'detail': '软件完成条件可测试，完整 9 放置、26 螺钉紧固、出料的几何和工艺反馈未全部验证。'},
        {'gate': 'G7', 'status': 'NOT_ESTABLISHED', 'detail': '产线完整合法调度尚不可执行。固定放置链与中央区保守互斥保留，独立送料并行证据缺失，无法证明可优化自由度。软件测试诊断另报。'}]
    result = {'checked_at': datetime.now(timezone.utc).isoformat(), 'full_assembly_ready': False,
              'full_assembly_makespan_s': None, 'evidence_level': 'PROVISIONAL_MODEL',
              'scope': 'assembly_v1 readiness only; training blocked', 'provenance': provenance,
              'gates': gates, 'candidate_actions': len(actions), 'action_status_counts': dict(statuses),
              'initial_mapping_issues': mapping_issues,
              'source_integrity': integrity, 'reset_reports': [str(p.relative_to(root)) for p in reset_files],
              'blockers': ['M5/M6 固定接口尚未确认', 'RA3 自动取钉、工具锁定、完整紧固未验证',
                           'M1–M8 完整取放与退出路径未验收', '完整工序/工具/转换时长缺失',
                           '全链完成条件、供料并行路径和完整基准未验证', '产品内部 66 对接触仍需逐对工程判定']}
    (root / 'reports/Readiness.json').write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf-8')
    lines = ['# V1 中央调度 Readiness', '', '完整装配 readiness 为 **BLOCKED**，Full Assembly Lead Time = **NA**。',
             '数据等级为 PROVISIONAL_MODEL，仅描述未完整标定的产线配置。所有算法 smoke 结果为独立 SOFTWARE_TEST。', '',
             '|门槛|状态|依据|', '|---|---|---|']
    lines += [f"|{g['gate']}|{g['status']}|{g['detail']}|" for g in gates]
    lines += ['', f"候选槽位 {len(actions)}，状态计数 `{dict(statuses)}`。", '',
              '### 源数据版本', '', f"源目录 `{source}`。", f"RDK SHA-256 `{provenance.get('rdk_sha256', 'NA')}`。",
              f"审查报告 RoboDK 版本 `{provenance.get('reported_robodk_version', 'NA')}`，当前实测版本见 Reset/RoboDK 报告。",
              f"数据版本 `{provenance.get('data_version', 'NA')}`。源选择依据是用户路径和螺钉供料证据，未按修改时间推断。", '',
              '### 尚未解决', ''] + [f'- {b}' for b in result['blockers']]
    lines += ['', '### 完成边界', '',
              '初始散件与螺钉位于已定义供料状态，首次必要动作起计，全部必需放置和紧固完成后执行产品转运及输送出站。两个出料动作属于同一个 OUTPUT 父任务，不再给父任务额外叠加时长。',
              '预装产品搬运是局部几何回放，不可用作 PRODUCT_COMPLETE。0 对静态碰撞和碰撞配对总数均不能替代全动态路径验证。',
              '重新打开 RDK 仅在本项目专用实例中恢复模拟状态，复位前等待本项目子进程结束；对象 ID 不作为永久标识。']
    (root / 'reports/Readiness_Report_CN.md').write_text('\n'.join(lines) + '\n', encoding='utf-8')
    return result
