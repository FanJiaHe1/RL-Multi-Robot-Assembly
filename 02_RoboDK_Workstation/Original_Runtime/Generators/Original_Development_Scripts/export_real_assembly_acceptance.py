"""Package this round's measured evidence without changing source or training data."""
import csv
from datetime import datetime
import json
from pathlib import Path
import shutil
import sys

ROOT = Path.cwd()
sys.path.insert(0, str(ROOT))
from src.assembly.integration import audit_bindings
from src.backends.robodk_backend import atomic_json, sha256
from src.reporting.session_results import SessionResult, write_csv, write_text

OUT = Path(sys.argv[1]).resolve()
OUT.mkdir(parents=True, exist_ok=True)
audit_dir = Path((ROOT / 'reports/current_assembly_audit_path.txt').read_text(encoding='utf-8').strip())
def read(path):
    return json.loads(Path(path).read_text(encoding='utf-8-sig'))

registry = audit_bindings(ROOT)
reset = read(ROOT / 'reports/Reset_Validation.json')
scopes = read(ROOT / 'reports/Real_Interface_Validation.json')
base = read(ROOT / 'reports/RoboDK_base_transfer_Validation.json')
source = read(ROOT / 'reports/Source_Integrity.json')
baseline = read(ROOT / 'reports/Rule_Based_RoboDK_Preflight.json')
native = read(ROOT / 'reports/Live_Station_Programs.json')
tests = (ROOT / 'reports/Real_Assembly_Guards_Test.log').read_text(encoding='utf-8')
assert reset['status'] == scopes['status'] == 'PASS'
assert len(reset['iterations']) == 5 and all(v['pass'] and not v['differences'] for v in reset['iterations'])
assert source['unchanged'] and registry['complete_production_actions'] == 0 and baseline['status'] == 'BLOCKED'
assert '41 passed' in tests
assert len(scopes['results']) == 6 and all(v['status'] == 'PASS' for v in scopes['results'])

start = datetime.strptime(audit_dir.name.removeprefix('真实装配接通_'), '%Y-%m-%d_%H-%M-%S').astimezone()
with (ROOT / '训练结果/全部训练汇总.csv').open(encoding='utf-8-sig', newline='') as handle:
    sessions = [r for r in csv.DictReader(handle) if datetime.fromisoformat(r['started_at']) >= start]
assert all(r['actual_training_started'] == 'false' and r['scenario'] == 'assembly_v1' for r in sessions)

timings = []
for action in registry['actions']:
    timings.append({'action_id': action['action_id'], 'action': action['action'],
        'evidence_type': 'LOGICAL_EVENT_WAIT' if action['logical_only'] else 'MISSING_COMPLETE_MACRO',
        'scope': 'next event' if action['logical_only'] else 'complete high-level action including handoff/tool/retreat',
        'motion_clock_s': None, 'model_estimate_s': None, 'commanded_wait_s': None,
        'complete_duration_s': None, 'tool_duration_s': None, 'process_wait_s': None,
        'source': 'config/actions.yaml', 'eligible_for_training': False})
trace_reports = []
for result in scopes['results']:
    report = read(Path(result['result_folder']) / '真实装配验证.json')
    trace = read(report['timing_trace'])
    timings.append({'action_id': result['action_id'], 'action': 'BASE' if result['action_id'] == 0 else report['action'],
        'evidence_type': 'ROBODK_VERIFIED_LOCAL_MOTION_CLOCK', 'scope': result['scope'],
        'motion_clock_s': trace['motion_sim_clock_sum_s'], 'model_estimate_s': None,
        'commanded_wait_s': None, 'complete_duration_s': None, 'tool_duration_s': None, 'process_wait_s': None,
        'source': report['timing_trace'], 'eligible_for_training': False})
    trace_reports.append({'action_id': result['action_id'], 'file': report['timing_trace'],
                          'executed_motion_count': trace['executed_motion_count'],
                          'tool_state_calls': sum(v['instruction'] == 'setJoints' for v in trace['records'])})
with (ROOT / 'data/operation_durations.csv').open(encoding='utf-8-sig', newline='') as handle:
    for row in csv.DictReader(handle):
        if row['source_type'] != 'PARTIAL_MOTION_ESTIMATE':
            continue
        timings.append({'action_id': None, 'action': row['task_id'], 'evidence_type': 'HISTORICAL_MODEL_ESTIMATE_ONLY',
            'scope': row['measurement_scope'], 'motion_clock_s': None, 'model_estimate_s': float(row['motion_time_s']),
            'commanded_wait_s': None, 'complete_duration_s': None, 'tool_duration_s': None, 'process_wait_s': None,
            'source': row['source_file'], 'eligible_for_training': False})
for program in native['programs']:
    for instruction in program['instructions']:
        if instruction.get('Type') == 6:
            timings.append({'action_id': None, 'action': program['name'], 'evidence_type': 'DISABLED_LEGACY_PROGRAM',
                'scope': 'declared instruction only; not a current process wait', 'motion_clock_s': None,
                'model_estimate_s': None, 'commanded_wait_s': instruction['Pause'] / 1000,
                'complete_duration_s': None, 'tool_duration_s': None, 'process_wait_s': None,
                'source': 'reports/Live_Station_Programs.json', 'eligible_for_training': False})
write_csv(ROOT / 'data/operation_timing_evidence.csv', list(timings[0]), timings)

session = SessionResult(ROOT, scenario='assembly_v1', evidence_level='ROBODK_REPLAY_VERIFIED')
with session.recording():
    print('汇总真实装配接通验收。仅局部动作通过，完整装配仍受阻；本轮无软件示例训练。')
    evidence = session.folder / '验收证据'
    evidence.mkdir()
    names = ['Doctor.json', 'Reset_Validation.json', 'RoboDK_base_transfer_Validation.json',
             'BASE_End_State_Review.json', 'Live_Station_Programs.json', 'Real_Action_Bindings.json',
             'Extracted_Motion_And_Tool_Instructions.json', 'Real_Interface_Validation.json',
             'Rule_Based_RoboDK_Preflight.json', 'Source_Integrity.json', 'Real_Assembly_Guards_Test.log',
             'Real_DQN_Gate.log', 'Real_PPO_Gate.log', 'Full_Reset_Integration_Run.log']
    for name in names:
        shutil.copy2(ROOT / 'reports' / name, evidence / name)
    for path in [audit_dir / 'doctor.log', audit_dir / 'reset.log', audit_dir / 'base_transfer.log']:
        shutil.copy2(path, evidence / ('首次_' + path.name))
    for action in [15, 16, 17, 18, 19]:
        shutil.copy2(ROOT / f'reports/Action_{action}_First_Feed.json', evidence / f'Action_{action}_First_Feed.json')
    for trace in trace_reports:
        shutil.copy2(trace['file'], evidence / f"动作{trace['action_id']}_运动工具记录.json")
    write_csv(session.folder / '工序计时证据.csv', list(timings[0]), timings)
    shutil.copy2(ROOT / 'reports/23动作接通表.csv', session.folder / '23动作接通表.csv')
    summary = {'generated_at': datetime.now().astimezone().isoformat(), 'status': 'PARTIAL_INTEGRATION_FULL_ASSEMBLY_BLOCKED',
        'RoboDK_connection': 'PASS', 'RoboDK_version': reset['RoboDK_version'], 'api_port': reset['api_port'],
        'reset_repetitions': 5, 'reset_result': 'PASS', 'object_count': 167, 'screw_count': 26,
        'action_registry_slots': 23, 'registered_partial_interfaces': 6, 'verified_partial_interfaces': 6,
        'complete_production_actions': 0, 'logical_wait_actions': 1,
        'missing_current_placement_macros': ['M2','M3','M4','M5','M6','M7','M8'],
        'legacy_placement_needing_migration': ['M1'],
        'missing_RA3_macros': ['M1_FASTEN','M2_FASTEN','M3_FASTEN','M4_FASTEN','M7_FASTEN','M8_FASTEN'],
        'missing_complete_duration_count': 22, 'full_rule_baseline_complete': False,
        'assembly_makespan_s': None, 'actual_training_started': False,
        'DQN_training_gate': 'BLOCKED', 'PPO_training_gate': 'BLOCKED', 'M5_M6_user_decision': 'UNCONFIRMED_KEEP_GATES',
        'base_endpoint_contacts': base['endpoint_full_map_contacts'], 'unit_and_guard_tests': '41 passed',
        'source_integrity': source, 'result_folder': str(session.folder), 'prior_check_sessions': sessions,
        'trace_reports': trace_reports}
    atomic_json(session.folder / '本轮验证汇总.json', summary)
    lines = [
        '真实 RoboDK 装配接通验收', f'生成时间：{summary["generated_at"]}', '',
        '结论：连接正常；6 个局部接口通过；0/23 个完整生产动作可连续派发。完整 Rule-Based 装配未完成，完整产品模拟时间 = NA。未启动真实 DQN/PPO，也未重复软件示例训练。', '',
        '1. 真实连接与 Reset',
        f'RoboDK {reset["RoboDK_version"]}，专用离线端口 127.0.0.1:{reset["api_port"]}。doctor 依赖/路径检查通过；连接由真实 reset/replay API 执行证实。',
        '先按要求实际执行 doctor、validate --scope reset、replay --scope base_transfer。随后扩展 Reset 再执行 5 次，全部通过；每次恢复 167 个场景项、26 颗螺钉，差异和静态碰撞均为空。',
        '扩展覆盖：三台机械臂、RA2 TCP/参考系、六条输送轴、H4/H5 套筒、批头/锁定/主轴参数、螺钉父对象及位姿、全部库存、任务/放置/紧固状态、完成标志、待执行事件、资源租约以及旧协调器的 owner/token/queue/error。',
        'Reset 是工作副本的离线初始快照恢复；不是物理回零轨迹。旧布局 Reset 宏仍不被调用。', '',
        '2. 23 个动作的真实接通数量',
        '23/23 个槽位均已审计并登记来源、用途、代码哈希和缺口。源文件存在不代表完整动作已验证。',
        '6 个局部接口已实跑通过：BASE 几何转运、SUPPLY_A 首件 130 mm、SUPPLY_B 首件 100 mm、SUPPLY_H3/H4/H5 各首颗 27 mm。',
        '五类供料调用原生 MoveJ，保持真实到位状态，核对父对象、刚体随动、到位坐标、完整碰撞表和工作区；确认库存未消费、机械臂未被移动后再显式 Reset。',
        '完整生产动作 0/23。WAIT 为已有逻辑事件等待，不是第 23 个机器人运动宏；因此缺完整工序时长的物理动作是 22 个。',
        'BASE 原脚本结束后会自动复位；末态恢复完整碰撞表还报告 Fixture_Carrier_CONCEPT / Base Plat 接触。此接触尚未作为连续工序的受约束支承条件验收，故保留阻塞，未通过关闭检查来接续。', '',
        '3. 已有代码与真实缺失',
        'BASE：现有 MoveJ/MoveL 几何路径可复验，已与动作 0 的诊断入口关联；还缺状态保持的生产接口、底盘/工装末态接触验收及完整工具时间。',
        'M1：有旧布局 trial_ra1_support.py / validate_pilot_chain.py。旧程序采用采样 setJoints、旧 TCP/载具，并瞬移工件，不等于当前布局可执行的完整装配宏。需要迁移。',
        'M2–M8：缺当前三机器人工作站的完整取放/装配/退离路径。robot_controller.py 只是执行器；Validated_Paths.json 仍为空。',
        'RA3：M1/M2/M3/M4/M7/M8 六批紧固宏均缺。现有 screw_tool_controller.py 只提供批头选择、螺纹帧和软件位置标志；旧 Reference_Runtime 是六台 PiPER 的预摆装螺钉演示，不能直接当作当前 RA3 的取钉/紧固轨迹。',
        '供料：首次呈送已接通，后续逐件推进、机械臂取走确认、缺料处理和库存消费还需与取放/紧固宏联调。',
        'OUTPUT_LOAD / OUTPUT_CONVEY：有预摆装产品转运/出料脚本，已登记来源；它们先设置成品状态或打开预摆成品快照，不能证明上游装配完成。需要从真实已装配末态接续，迁移旧端口绑定。',
        '当前 Station 的 3 个原生传送带程序和 8 个 Python 条目均在 Historical_Programs_NOT_FOR_EXECUTION 分组。没有把历史条目恢复成可执行生产程序。', '',
        '4. 计时',
        '所有 22 个物理动作的完整工序时间仍为 NA。夹爪 setJoints、对象附着/释放和批头几何设置的 API 耗时不被当作执行器动作时间。未编造 RA3 转速、拧紧/等待时长。',
        '本轮记录了底盘原生运动 8 次（含一次 A 带进料和 7 次 RA2 运动），以及 5 次独立首件供料运动。下列是调用期间的 RoboDK SimulationTime 差值之和，不是完整工序时长，不能相加当作整件周期：',
    ]
    for item in scopes['results']:
        name = next(a['action'] for a in registry['actions'] if a['action_id'] == item['action_id'])
        lines.append(f'  {name}: {item["motion_sim_clock_sum_s"]:.3f} 秒；单次局部样本；完整动作时间 NA。')
    lines += [
        '底盘局部记录已经包含 A 带运动，不能再把独立 SUPPLY_A 样本重复计入。SimulationTime 是模拟时钟，调用间隔受 API/IPC 和仿真调度影响。',
        '历史 BASE/OUTPUT 分段运动模型估算另列为 HISTORICAL_MODEL_ESTIMATE_ONLY，不写入完整 duration_model。三个禁用原生程序的 200 ms Pause 已提取，但不是当前真实装配的等待参数。',
        '计时说明参考 RoboDK 官方文档：https://robodk.com/doc/en/PythonAPI/robodk.html#robodk.robolink.Robolink.SimulationTime',
        '周期估算条件：https://robodk.com/doc/en/General-Cycle-Time.html', '',
        '5. M5/M6、规则基准和训练门禁',
        '用户已确认 M5/M6 固定方式尚未确认。保留 M5_INTERFACE_GATE 与 M6_INTERFACE_GATE，M6 继续依赖 M5 接口，M7/出料继续受相应门槛约束。iso58/59 接收件、联轴器夹紧、安装顺序及完整 BOM/工具/行程/力矩均待确认。',
        'baseline --backend robodk 实际执行了完整工序预检，返回 BLOCKED（退出码 2），没有执行伪装配。报告包含依赖顺序和含供料/逐钉交接的待执行序列。当前还没有可完成整件的生产派发器及 Rule-Based 执行链。',
        '真实 assembly_v1 的 DQN/PPO 入口分别实测返回拒绝启动，actual_training_started=false。新增完整 RoboDK 基准证据门槛；仅改动作状态或提供局部回放报告不能满足它。',
        '完整产品模拟装配时间 = NA；真实产线改善率 = NA。', '',
        '6. 下一步必须完成',
        '① 验收 BASE 工装支承接触并实现无自动复位的连续派发；避免送料重复。',
        '② 把 M1 旧路径迁移至当前 TCP/料位；实现并逐项验证 M2–M8 的运动、工件附着/释放、到位和退离。M5/M6 必须先补齐用户确认的工艺接口。',
        '③ 为 RA3 六批紧固建立逐钉取料、工具确认、接近、插入/旋拧、完成反馈与退刀路径，并连接供料队列；确认 26 钉是否覆盖最终 M5/M6 固定要求。',
        '④ 从真实成品状态接入 OUTPUT_LOAD/OUTPUT_CONVEY，完善资源互锁、故障恢复及生产 dispatch；保持原碰撞/工作区约束。',
        '⑤ 对完整动作及工具/等待分量采集有边界的时间，跑通完整 Rule-Based 单件流程并独立核对所有工件、螺钉、出料和 Reset；形成与场景/配置哈希绑定的完整基准证据。之后才允许真实场景 DQN/MaskablePPO。', '',
        '7. 保存与使用', f'本轮汇总目录：{session.folder}',
        f'所有每次会话：{ROOT / "训练结果/真实装配"}',
        f'双击：{ROOT / "Start_RL.cmd"}',
        '选择 7 → 3：重新验证六个局部接口；7 → 4：完整 Reset；7 → 5：23 动作审计；7 → 6：完整规则装配预检（当前明确受阻）。',
        '本轮没有重复训练六动作软件示例。软件测试、模型估算和 RoboDK 验证记录保持区分。', '',
        '验证与原件保护',
        '41 项核心/真实接口/隔离测试通过；仅运行守卫与状态测试，没有进行算法训练。',
        f'源工作站包 {source["files_checked"]} 个文件哈希核对未改、未新增、未缺失。原动作编号、依赖、资源约束、验证状态及完整时长均保留；只新增实际诊断绑定与计时证据。',
    ]
    write_text(session.folder / '真实装配接通验收.txt', '\n'.join(lines) + '\n')
    # Refresh the existing user-facing blocker checklist with exact per-action entries.
    checklist = []
    for a in registry['actions']:
        if a['logical_only']:
            continue
        checklist.append({'类别': '动作', '任务或动作': a['action'], '现有程序位置': a['source_files'],
                          '缺失内容': a['missing'], '能否从现有工程复用': '仅限登记的来源和证据范围',
                          '下一步具体工作': a['missing'],
                          '验收条件': '当前工作副本完整执行、真实状态交接、完成条件、碰撞及工作区检查和完整计时通过',
                          '状态': '局部接口通过，完整宏仍受阻' if a['diagnostic_scope'] else '完整宏未验证/未实现'})
    write_csv(ROOT / 'reports/真实装配待完成清单.csv', list(checklist[0]), checklist)
    session.finish('completed', reason='本轮局部接通验收完成；完整装配仍 BLOCKED，整件时间 NA')
    for name in ['真实装配接通验收.txt', '23动作接通表.csv', '工序计时证据.csv', '本轮验证汇总.json']:
        shutil.copy2(session.folder / name, OUT / name)
    atomic_json(ROOT / 'reports/Real_Assembly_Acceptance_Final.json', summary)
    print(json.dumps({'outputs': str(OUT), 'result_folder': str(session.folder),
                      'partial_interfaces': 6, 'complete_production_actions': 0,
                      'full_assembly_time': None}, ensure_ascii=False))
