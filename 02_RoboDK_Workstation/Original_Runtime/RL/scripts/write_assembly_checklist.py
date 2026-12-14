"""Export the inspected action gaps as a UTF-8 CSV for Excel."""
from pathlib import Path
import csv

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT.parent / 'SB_IAR_ScrewFeed'
CELL = SOURCE / 'Project/integrated_repair'


def locations(*items):
    return ' | '.join(str(path) + (f'  {symbol}' if symbol else '') for path, symbol in items)


def file(relative, symbol=''):
    return CELL / relative, symbol


def prep(relative, symbol=''):
    return SOURCE / 'rl_preparation' / relative, symbol


def project(relative, symbol=''):
    return ROOT / relative, symbol


ROWS = [
    ('动作', 'BASE · RA2 底盘',
     locations(file('scripts/validate_fr5_base_transfer.py', 'J / L / grip / 顶层复验'),
               file('scripts/validate_right_infeed_segment.py', '顶层 A 带首段 130 mm'),
               project('src/backends/robodk_backend.py', 'RoboDKExecutionBackend.replay_scope'),
               file('scripts/assembly_sequence.py', 'execute_next_verified_operation'),
               file('data/Validated_Paths.json')),
     '当前 BASE 局部脚本自带 A 带进料、抓放和复位。缺少可连续派发的 BASE 前置/后置、原位状态交接和已登记完整路径。动作库为空。',
     '可复用当前布局已复验的几何段和夹爪动作。',
     '拆分 A 带到位和 BASE 抓放，绑定夹具/载荷/TCP/起止状态及等待臂，复验释放后状态并登记路径。计时避免重复计入送料。',
     'A 带只执行一次，BASE 放稳，夹爪松开并退离；后继动作可接续；全过程记录通过。',
     '已有局部程序，完整宏动作未登记及验证'),
    ('动作', 'M1 · RA1 Support Base',
     locations(file('legacy_scripts/validate_pilot_chain.py', 'stage / 顶层两工件序列'),
               file('data/RA1_Support_Trial.json'), file('data/Pilot_Chain_Final_Layout.json'),
               file('scripts/validate_gripper_migration.py', '夹爪与法兰随动局部复验')),
     '历史两工件试跑依赖旧布局、旧路径与取件位置。当前站只有夹爪与随动复验，M1 全段未登记。',
     '可复用旧取放顺序、夹爪几何和候选姿态。',
     '用当前 B 带取料位和 RA1 姿态，在 BASE 已放置的状态复验接近、抓取、携带、插入、释放及退场。',
     '当前场景和碰撞配置下全段通过，支座确认装到 CAD 目标，能够交给首个紧固批次。',
     '历史程序存在，当前布局未验证'),
    ('动作', 'M2/M4/M7 · RA2',
     locations(file('config/assembly_sequence.yaml', 'stages'), file('data/Final_CAD_Poses.json'),
               file('data/Infeed_Allocation.json'), file('scripts/robot_controller.py', 'RobotController.execute'),
               project('config/actions.yaml', 'M2 / M4 / M7')),
     '当前集成交付中只找到任务、送料位置、CAD 安装位与通用执行框架，未找到这三件各自的完整取放程序。',
     '可复用 FR5 底盘脚本的路径采样方法、工具及碰撞门禁。',
     '按三件各自的抓持/载荷和已装零件状态生成取料、插入、释放及退场段，逐件复验。',
     '每件从 A 带取料，目标安装位和父对象核验，中央区释放并登记时长。',
     '专用完整程序缺失'),
    ('动作', 'M3/M5/M6/M8 · RA1',
     locations(file('config/assembly_sequence.yaml', 'stages'), file('data/Final_CAD_Poses.json'),
               file('data/Infeed_Allocation.json'), file('scripts/robot_controller.py', 'RobotController.execute'),
               project('config/actions.yaml', 'M3 / M5 / M6 / M8')),
     '当前集成交付中未找到这四件的完整取放程序。M5/M6 另有固定接口门槛。',
     '可复用 RA1 夹爪/随动复验、M1 历史抓放模式及现有 CAD 位姿。',
     '逐件建立 B 带取料和安装路径；先确认 M5/M6 接口再执行对应装配动作。',
     '当前场景下逐件负载路径与安装动作通过，位置、夹持、退出和互锁信号可复查。',
     '专用完整程序缺失'),
    ('紧固', 'RA3 · H3/H4/H5 批头与取钉',
     locations(file('scripts/screw_tool_controller.py', 'ScrewToolController.select / match_bom'),
               file('data/RA3_Bit_Dock_Probe.json'), prep('scripts/check_screw_queue.py', '三轨索引验证'),
               file('legacy_scripts/RA3_Fastening_BLOCKED.py', '历史入口仅写入 BLOCKED 状态')),
     '选择机构、规格校验和 26 个候选供料位存在。当前只有模拟锁定和索引几何，缺少 RA3 自动取钉、持钉确认与退出动作。',
     '可复用规格与轴位置检查、索引坐标和 H3/H4/H5 库存。',
     '为三种批头分别验证切换后就绪、拾取、保留螺钉和安全退出，连通供料状态。',
     '所需规格下 RA3 能重复取钉，库存准确减一，失败时保留库存并锁定下一次派发。',
     '批头及索引可复用，取钉入口缺失'),
    ('紧固', 'RA3 · 六批次 26 颗螺钉',
     locations(file('scripts/screw_tool_controller.py', 'ScrewToolController.thread_frames / spindle_stop'),
               file('data/External_Screw_Inventory.json'),
               project('config/tasks.yaml', 'M1_FASTEN / M2_FASTEN / M3_FASTEN / M4_FASTEN / M7_FASTEN / M8_FASTEN')),
     'thread_frames 仅计算螺距推进帧，未实现当前布局下持钉、对孔、插入、紧固确认及释放的一体化入口。',
     '可复用螺丝清单、批头匹配、螺距计算和安装 CAD 位姿。',
     '从首颗开始，将就绪、持钉、对位、模拟紧固、退出和单颗完成记录连通；扩展至六批次。',
     '26 个唯一螺钉完成记录与装配目标一致，失败可区分，批次不可重复计数。',
     '完整紧固程序及反馈缺失'),
    ('工艺', 'M5_INTERFACE_GATE / M6_INTERFACE_GATE',
     locations(file('config/assembly_sequence.yaml', 'M5 / M6 dependency_note'),
               file('data/Corrected_Component_Manifest.json'),
               file('data/Finished_Product_With_Screws_Transfer.json', 'internal_contacts'),
               project('config/tasks.yaml', 'M5_INTERFACE_GATE / M6_INTERFACE_GATE')),
     '蜗杆/FK10 与电机/联轴器的固定接口、iso58/59 与夹紧位置需确认；最终产品内部接触仍需判读。',
     '可复用装配 CAD、紧固件清单和接触清单。',
     '确认接收件、紧固方式、可进入方向与允许配合接触；用证据更新两个独立工艺门槛。',
     '两个接口均有可复查设计/配合记录和安装顺序，并验证实际可达。',
     '工艺未确认'),
    ('时长', '完整宏动作及工具/等待',
     locations(project('data/operation_durations.csv'), prep('raw_data/Operation_Times.csv'),
               prep('scripts/collect_audit.py', '记录 Move 仿真时钟与分段运动估计')),
     '底盘 RA2 运动估时 18.34749 秒；23.639 秒为含 A 带的累计 Move 仿真时钟。27.98110/31.008 秒来自预装模型转运。单次索引也只有局部时间。',
     '可复用计时采集和参考数据。动作总时长列仍为 NA。',
     '逐个已复验宏动作记录起止，并分别测工具切换、抓放、紧固与等待；统一口径，扣除 API 和 Reset 开销。',
     '必需动作时间覆盖完整流程，有来源、测量边界和可重放样例；供料与抓放时间无重叠计入。',
     '完整宏动作时长缺失'),
    ('供料', 'SUPPLY_A/B/H3/H4/H5',
     locations(file('scripts/validate_right_infeed_segment.py', '顶层 A 带首段'),
               prep('scripts/validate_stock_index.py', 'main / sweep'), prep('scripts/check_screw_queue.py'),
               file('scripts/zone_scheduler.py', 'ZoneScheduler.conveyor_allowed')),
     'A 带首段与螺钉轨索引有几何证据。B 带当前流程、连续补料及取走确认尚未形成可重复握手。',
     '可复用送料机构、站位、索引检查和允许输送的条件。',
     '连通准备、到位停带、占用、取走确认、剩余库存和下一次到位；在两带及三轨分别复验连续请求。',
     '未到位不可取，未松手不可移动，取走后库存精确更新，连续供料可重复。',
     '已有局部程序，握手与连续供料未联调'),
    ('互锁', '中央装配区、夹具、三臂等待位',
     locations(file('scripts/zone_scheduler.py', 'ZoneScheduler.grant / verify / release / recover'),
               file('scripts/probe_safe_homes.py'),
               project('src/core/safety_gate.py', 'SafetyGate'), project('config/resources.yaml')),
     '软件租约与互斥存在。组合路径、各等待姿态和 RA3 包络需在完整执行链核验；供料独立并行尚无足够证据。',
     '可复用互斥、资源模型、超时和恢复入口。',
     '逐个宏动作绑定其它两臂已核验等待位和安全退出条件，复测夹具占用、异常停机与恢复。',
     '场景执行明确获得和释放租约，碰撞或超时锁住后继任务。只有通过组合验证的并行才启用。',
     '模型互斥可用，真实动作未联调'),
    ('完工', 'OUTPUT_LOAD / OUTPUT_CONVEY / 整件完成',
     locations(file('scripts/validate_finished_with_screws_transfer.py', 'J / L / grip / 顶层预装几何转运'),
               prep('scripts/check_loaded_outfeed.py', '带预装模型的索引'),
               project('src/core/state_store.py', 'StateStore.product_complete'),
               project('src/backends/robodk_backend.py', 'RoboDKExecutionBackend.dispatch')),
     '预装成品转运和带载出料有局部几何证据。还缺散件放置/紧固凭据传递、实际出料到位以及整件执行链。',
     '可复用转运动作、出料带检测以及模型的完成谓词。',
     '从散件起完成 9 放置、六批次 26 钉，再由已确认成品状态派发装载和输送；连通终点检测。',
     '唯一产品完整走完并由独立事件确认出站，有同口径周期和完成记录。',
     '局部几何已验证，完整完工入口缺失'),
    ('研究', '有效调度选择',
     locations(project('src/audit/readiness.py', 'audit / G7'), project('config/resources.yaml'),
               project('reports/Readiness_Report_CN.md')),
     '真实动作和时间齐备前尚无法测量有效调度选择。中央区保守互斥，独立供料并行未验证。',
     '可复用规则基线、合法动作诊断与配对评估。',
     '在运行门槛通过后统计非等待合法选择，记录合法调度在同一场景中的工期差异。',
     '有可重放且可比较的不同合法排程，或给出固定工艺顺序导致选择受限的证据。',
     '研究问题，待运行门槛通过后评估'),
]

if __name__ == '__main__':
    output = ROOT / 'reports/真实装配待完成清单.csv'
    with output.open('w', encoding='utf-8-sig', newline='') as handle:
        writer = csv.writer(handle)
        writer.writerow(['类别', '任务或动作', '现有程序位置', '缺失内容', '能否从现有工程复用',
                         '下一步具体工作', '验收条件', '状态'])
        writer.writerows(ROWS)
    print(output)
