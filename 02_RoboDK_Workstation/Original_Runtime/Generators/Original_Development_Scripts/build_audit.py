"""Build the RL preparation datasets from the saved station evidence."""
import ast
import csv
import hashlib
import json
import statistics
import sys
from collections import Counter, defaultdict
from graphlib import TopologicalSorter
from pathlib import Path

root = Path(sys.argv[1])
project = root / "Project/integrated_repair"
audit = root / "rl_preparation"
raw, models, analysis, reports, manifests = [audit / s for s in ("raw_data","models","analysis","reports","manifests")]
for folder in (raw, models, analysis, reports, manifests, audit/"environment"):
    folder.mkdir(exist_ok=True, parents=True)


def load(file):
    return json.loads(file.read_text(encoding="utf-8-sig"))


def write(path, content):
    path.write_text(content.strip()+"\n", encoding="utf-8")


def save(path, data):
    write(path, json.dumps(data, ensure_ascii=False, indent=2))


def table(path, rows):
    keys = list(dict.fromkeys(k for row in rows for k in row))
    with path.open("w", newline="", encoding="utf-8-sig") as file:
        writer = csv.DictWriter(file,fieldnames=keys,restval="NA")
        writer.writeheader()
        for row in rows:
            writer.writerow({k:json.dumps(v,ensure_ascii=False) if isinstance(v,(tuple,list,dict)) else "NA" if v is None else v
                             for k,v in row.items()})


# Compare the configured dependency order, feed bindings, product poses, and screw inventory.
stages = load(project/"config/assembly_sequence.yaml")["stages"]
parts = {p["name"]:p for p in load(project/"data/Infeed_Allocation.json")}
poses = {p["name"]:p for p in load(project/"data/Final_CAD_Poses.json")}
stock = load(project/"data/External_Screw_Inventory.json")
assert len(stages)==len(parts)==len(poses)==9 and len({s["rdk_name"] for s in stock})==26==len(stock)
tasks, edges = [], []


def task(key, kind, part, component, robot, tool, resources, parents, pick, place, program, verified, done, screws=()):
    tasks.append(dict(id=key,category=kind,part=part,component_id=component,robot=robot,tool=tool,resources=resources,
                      predecessors=list(parents),pick_location=pick,assembly_location=place,
                      program=program,verification=verified,completion_condition=done,screws=list(screws)))
    edges.extend(dict(predecessor=p,successor=key,reason=why) for p,why in parents.items())


gate = None
for row in stages:
    key, part, component, owner = row["id"],row["part"],row["component"],row["owner"]
    feed = parts[part]
    predecessors = {p:"装配配置顺序" for p in row["depends_on"]}
    if gate:
        predecessors[gate] = "保守工艺门槛，等待前序紧固/接口确认"
    task(key,"放置",part,component,owner,"RobotiQ 2F85" if owner.startswith("RA1") else "FR5 CAD 夹爪",
         [feed["conveyor"],"夹具","Central_Assembly_Zone"],predecessors,
         {"frame":feed["frame"],"index_mm":feed["pick_axis_mm"],"world_mm":feed["pick_center_world"]},
         poses[part]["world_pose"],"validate_fr5_base_transfer.py" if key=="BASE" else "NA",
         "底盘几何复测通过" if key=="BASE" else "完整放置待验证","达到 CAD 位姿，释放后退，机械臂退出共享区")
    screws = [s for s in stock if s["group"]==part]
    gate = None
    if screws:
        assert row["expected_connection_screws"]==len(screws)
        gate = key+"_FASTEN"
        task(gate,"紧固批次",part,component,"RA3_PiPER",sorted({f"H{s['hex_bit_mm']}" for s in screws}),
             ["夹具","螺丝送料","Central_Assembly_Zone"],{key:"放置及退出完成"},screws[0]["feed_pick_frame"],
             [{"screw":s["rdk_name"],"native_transform":s["native_transform"]} for s in screws],
             "NA","抓取/插入/紧固待验证","该批全部螺丝紧固后工具退出并确认结果",[s["rdk_name"] for s in screws])
    elif row["expected_connection_screws"] is None:
        gate=key+"_INTERFACE_GATE"
        task(gate,"接口待定",part,component,"RA3_PiPER（候选）","NA",["夹具"],{key:"装配几何已确认后核查固定界面"},
             "NA","NA","NA","阻塞","核实 iso-58/59 或联轴器接口、工具和紧固要求")

task("OUTPUT","出料","成品","finished","RA2_FR5","FR5 CAD 夹爪",["夹具","Conveyor_Output","Conveyor_Transfer_Zone"],
     {"M8":"所有放置完成","M8_FASTEN":"最后批次紧固完成","M5_INTERFACE_GATE":"M5 接口关闭","M6_INTERFACE_GATE":"M6 接口关闭"},
     "Central_Fixture_Product_Datum","Conveyor_Output_CarrierPlate_CONCEPT","validate_finished_with_screws_transfer.py",
     "预装产品几何外部转运通过","装配和负载证据齐全，成品落托盘，FR5 退出")
dag={t["id"]:t["predecessors"] for t in tasks}
assert len(dag)==len(tasks) and set(p for parents in dag.values() for p in parents)<=set(dag)
topo=list(TopologicalSorter(dag).static_order())
save(models/"Assembly_Task_Graph.json",dict(tasks=tasks,topological_order=topo,acyclic=True,known_screws=len(stock),
     scope="放置取自配置，保守紧固门槛须以 CAD 与工艺证据确认，尚无已验证并行"))
table(models/"Task_Dependencies.csv",edges)

replays = [load(path) for path in sorted(raw.glob("validate_*-*.json"))]
assert len(replays)==12 and all(r["run"]["pass_scoped"] for r in replays)
gui = load(raw/"GUI_Program_Instructions.json")
labels = {"validate_gripper_migration":("RA1 夹爪与随动","GRIPPER"),"validate_right_infeed_segment":("A 带底盘首段","SUPPLY_A"),
          "validate_fr5_base_transfer":("FR5 底盘上台","BASE"),"validate_finished_with_screws_transfer":("FR5 成品外部转运","OUTPUT")}
motions, times, events, path_stats, timings=[],[],[],[],[]
for rec in replays:
    run = rec["run"]
    name, task_id = labels[run["program"]]
    for motion in rec["motions"]:
        motions.append(motion)
        robot = motion["robot"]
        state = "Gripping" if "Gripper" in robot or "Mechanism" in robot else "Moving"
        for start in (True,False):
            events.append(dict(run_id=run["run_id"],product_id="NA",timestamp_sim_s=motion["timestamp_sim_start_s" if start else "timestamp_sim_end_s"],
                event_type="MOTION_START" if start else "MOTION_END",robot_id=robot,task_id=task_id,
                component_id=1 if task_id in {"BASE","SUPPLY_A"} else "NA",state_before="Idle" if start else state,
                state_after=state if start else "Idle",source=motion["source_file"],status="STATE_INFERRED_FROM_BLOCKING_API"))
        times.append(dict(run_id=run["run_id"],operation=task_id,robot=robot,instruction=motion["instruction"],motion=motion["motion"],
                          wall_s=motion["wall_s"],sim_clock_s=motion["sim_clock_elapsed_s"],estimate_s=motion.get("motion_estimate_s"),
                          ratio=motion["ratio"],status=motion["status"]))
    events.append(dict(run_id=run["run_id"],product_id="NA",timestamp_sim_s="NA",event_type="REPLAY_SCOPE_COMPLETE",robot_id="NA",
                       task_id=task_id,component_id="NA",state_before="Checking",state_after="Reset verified",
                       source=run["evidence"],status=run["status"]))

indexes = load(project/"data/Conveyor_And_Screw_Index_Validation.json")["checks"]
for row in indexes:
    times.append(dict(run_id="index-"+row["axis"],operation="EMPTY_OUTFEED" if row["axis"]=="Conveyor_Output" else "FIRST_SCREW_INDEX",
                      robot=row["axis"],instruction=1,motion="MoveJ",wall_s=row["motion_wall_s"],
                      sim_clock_s=row["sim_clock_elapsed_s"],ratio=row["simulation_ratio"],status=row["status"]))
loaded=load(project/"data/Loaded_Outfeed_Validation.json")
queue=load(project/"data/Screw_Queue_Validation.json")
assert loaded["status"]==queue["status"]=="PASS"
assert sum(lane["count"] for lane in queue["lanes"])==len(stock)
times.append(dict(run_id="loaded-outfeed",operation="GEOMETRIC_CARGO_OUTFEED",robot="Conveyor_Output",
                  instruction=1,motion="MoveJ",wall_s=loaded["motion_wall_s"],sim_clock_s=loaded["sim_clock_elapsed_s"],
                  ratio=loaded["simulation_ratio"],status=loaded["status"]))
for missing in ("Full Assembly Lead Time","Screwdriver Fastening","Shared Zone Occupancy","Robot Waiting"):
    times.append(dict(operation=missing,status="Not Measured"))

for key,(label,_) in labels.items():
    group = [r for r in replays if r["run"]["program"]==key]
    assert len(group)==3
    timings.append((label,len(group),statistics.median(sum(m["sim_clock_elapsed_s"] for m in r["motions"]) for r in group),
                    statistics.median(r["run"]["wall_total_s"] for r in group)))
    for name in sorted(set(m["robot"] for m in group[0]["motions"])):
        ms = [m for m in group[0]["motions"] if m["robot"]==name]
        kind = Counter(m["motion"] for m in ms)
        summed = lambda value: sum(m[value] for m in ms) if all(m.get(value) is not None for m in ms) else None
        arm = all("joint_abs_changes_deg" in m for m in ms)
        path_stats.append(dict(robot=name,operation=label,program=key,run_id=group[0]["run"]["run_id"],movej=kind["MoveJ"],movel=kind["MoveL"],
                               tcp_mm=summed("tcp_distance_mm"),linear_axis_mm=summed("linear_travel_mm"),
                               joint_endpoint_travel_deg=[sum(t) for t in zip(*(m["joint_abs_changes_deg"] for m in ms))] if arm else None,
                               joint_direction_changes=[sum((a["end_joints"][i]-a["start_joints"][i])*
                                   (b["end_joints"][i]-b["start_joints"][i])<0 for a,b in zip(ms,ms[1:])) for i in range(6)] if arm else None,
                               estimate_s=summed("motion_estimate_s"),intermediate_endpoints=len(ms)-1,
                               returns_to_start=sum(m["end_joints"]==ms[0]["start_joints"] for m in ms) if arm else None,waiting_s=None))
path_stats.append(dict(robot="RA3_PiPER",operation="无已执行验证动作",movej=0,movel=0))
table(raw/"Robot_Motion_Instructions.csv",motions+gui)
targets=[dict(program=m["program"],source=m["source"],robot=m.get("robot"),instruction=m["instruction"],
              item_name="NA",frame=m.get("reference_frame"),tool=m.get("tcp"),target_kind=m["motion"],
              target_argument=m.get("target_argument",m.get("end_target_pose")),end_world_tcp=m.get("end_tcp_world"),
              end_joints=m.get("end_joints"),run_id=m.get("run_id"),
              status="Executed API target" if m["source"]=="Python API" else "Historical GUI program target")
         for m in motions+gui if m["motion"] in {"MoveJ","MoveL"}]
table(raw/"Robot_Targets.csv",targets)
table(raw/"Assembly_Events.csv",events)
table(raw/"Operation_Times.csv",times)
table(raw/"Test_Runs.csv",[r["run"] for r in replays])
table(analysis/"Robot_Path_Statistics.csv",path_stats)
table(analysis/"Robot_Utilisation.csv",[dict(robot=n,utilisation=None,waiting_s=None,reason="完整装配时钟和等待未采集")
    for n in ("RA1_PiPER","RA2_FR5","RA3_PiPER")])

calls=[]
for folder in ("scripts","legacy_scripts","rl_interface"):
    for file in sorted((project/folder).glob("*.py")):
        try:
            tree=ast.parse(file.read_text(encoding="utf-8-sig"))
        except SyntaxError as error:
            calls.append(dict(file=f"{folder}/{file.name}",line=error.lineno,call="PARSE_ERROR",code=str(error)))
            continue
        for n in sorted(ast.walk(tree),key=lambda n:getattr(n,"lineno",0)):
            if isinstance(n,ast.Call) and isinstance(n.func,ast.Attribute) and n.func.attr in (
                "MoveJ","MoveL","MoveC","MoveJ_Test","MoveL_Test","setJoints","setSpeed","setSpeedJoints","setRounding",
                "Pause","RunProgram","RunCode","setParentStatic","setCollisionActivePair","Connect","ConnectSafe"):
                calls.append(dict(file=f"{folder}/{file.name}",line=n.lineno,call=n.func.attr,code=ast.unparse(n),scope="静态调用，是否执行查复测数据"))
table(raw/"Python_Motion_Call_Sites.csv",calls)

constraints=[
    ("DEPENDENCY","Assembly_Task_Graph.json","前置工序全部完成","部分","统一工序事件"),
    ("ROBOT","StateStore 与忙闲反馈","指定机器人空闲、无错误","部分","活动状态事件"),
    ("TOOL","TCP 与批头配置","工具匹配并锁定","部分","RA3 取螺丝/换批头和锁定确认"),
    ("ZONE","ZoneScheduler 与 WorkspaceConstraints","几何互斥且租约有效","部分","并发全路径、RA3 待机占区"),
    ("PATH","Validated_Paths.json 与 RobotController","场景、起点、工具、路径验证一致","门禁有实现","目录为空"),
    ("FEED","轴位置与库存对象","工件/螺丝到位，索引已停止","部分","连续补料和缺料事件"),
    ("FIXTURE","夹具/产品状态","夹具就绪且工件已确认","待实现","夹具反馈与占用"),
    ("FAULT","StateStore 与超时","故障锁定资源并复位","部分","全链异常恢复档"),
]
save(models/"Action_Constraints.json",[dict(id=i,source=s,validity=v,implementable=p,missing=m) for i,s,v,p,m in constraints])
save(models/"Safety_Zones.json",{"workspace_mm":{"x":[0,12200],"y":[-1215,1215],"z":[0,2590]},
        **load(project/"config/safety_zones.yaml"),"scope":"软件配置与概念区，动态并发未验证"})
write(analysis/"Action_Mask_Design.md","# Action Mask 设计\n\n"+"\n".join(f"- {i} 依赖 {s}。条件为{v}，当前{p}，缺口为{m}。" for i,s,v,p,m in constraints))
write(analysis/"RL_Action_Space_Proposal.md","""# 高层动作空间

23 个候选槽位。9 个放置、6 个紧固批次、5 个送料请求（两条上料带和三条螺丝轨）、2 个出料步骤（上托盘和输送出站）、1 个有界等待。M5/M6 两个未知接口先作门槛。机器人固定分工。独立准备送料可作为并行研究候选，当前禁止把未经验证的同区运动记成并行能力。

观察空间候选包含 18 个关节角、18 个 TCP 位姿参数、3×7 忙闲状态、9×7 工件状态、26 个紧固状态、6×3 个送料/出料轴位置与完成状态，另加夹具、工具、进度、区占用、碰撞、故障和数据有效位。统一参考系和时钟后定维。

等待推进到下一个事件或超时。无合法动作且无待处理事件时终止。空路径库下调度器不得执行装配动作。""")
write(analysis/"Rule_Based_Baseline_Spec.md","""# 规则基准

以 DAG 已完成事件更新可用集合。固定分工，按优先级挑选第一个满足依赖、资源、工具、夹具和路径验证的动作。共享区一次仅给一个执行者。超时将资源保持锁定，直至确认恢复。

现有 StateStore、ZoneScheduler 与路径门禁可复用。逐件取放、紧固闭环、验证路径登记、可重复复位和统一事件是当前缺口。先取得完整规则基准周期，再比较学习策略。""")

sources=[project/"Group14_3Robot_Repaired.rdk",project/"data/FR5_Finished_With_Screws_Transfer_Completed.rdk"]
for folder, pattern in ((project/"scripts","*.py"),(project/"config","*.yaml"),(project/"rl_interface","*.py"),(root/"Environment","portable*.py"),(audit/"scripts","*.py")):
    sources.extend(sorted(folder.glob(pattern)))
sources.extend(project/"data"/file for file in ("Final_CAD_Poses.json","Infeed_Allocation.json","External_Screw_Inventory.json",
    "Integrated_Collision_Map.json","Screw_Infeed_Configuration.json","Conveyor_And_Screw_Index_Validation.json",
    "Loaded_Outfeed_Validation.json","Screw_Queue_Validation.json","Validated_Paths.json"))
table(manifests/"Source_Versions_SHA256.csv",[dict(path=p.relative_to(root).as_posix(),bytes=p.stat().st_size,
    sha256=hashlib.sha256(p.read_bytes()).hexdigest()) for p in sources])

snapshot = load(raw/"Station_Snapshot.json")
fmt = lambda v: "NA" if v is None else f"{v:.2f}"
path_table = """| 执行者 | 局部操作 | MoveJ | MoveL | TCP mm | 运动估时 s |
|---|---|---:|---:|---:|---:|
"""+"\n".join(f"| {r['robot']} | {r['operation']} | {r['movej']} | {r['movel']} | {fmt(r.get('tcp_mm'))} | {fmt(r.get('estimate_s'))} |" for r in path_stats)
timing_table = """| 局部操作 | 次数 | Move 仿真时钟累计中位数 s | 脚本墙钟中位数 s |
|---|---:|---:|---:|
"""+"\n".join(f"| {name} | {n} | {clock:.2f} | {wall:.2f} |" for name,n,clock,wall in timings)

station_text = f"""RoboDK {snapshot['RoboDK']}，本机仿真模式 {snapshot['runmode']}。工作站共 {snapshot['item_count']} 项，三台六轴机械臂为 RA1 AgileX PiPER、RA2 FAIRINO FR5、RA3 AgileX PiPER。对象树、父节点、会话 Item ID、工具、坐标系与关节限位见 Station_Inventory.csv 和 Robot_Configuration.csv。

3 个归档 GUI 输送程序各含 3 条 MoveJ、1 条速度设置和 1 条暂停。8 个归档 Python 宏，0 个独立 Target，4 个活跃入口使用外部 Python。历史出料程序的旧机构链接不用于现有验证。静态审查包含历史代码的运动调用。"""
task_text = """当前有 9 个放置、6 个紧固批次（26 颗螺丝）和 1 个出料，共 16 个工序节点，另有 M5/M6 两个待确认的固定接口门槛。图无环、前置节点齐全、无重复工件或螺丝。

配置放置顺序为 BASE → M1 → M2 → M3 → M4 → M5 → M6 → M7 → M8。RA1 执行 M1/M3/M5/M6/M8，RA2 执行 BASE/M2/M4/M7 和出料，RA3 执行紧固。放件后机械臂须退出共享区，紧固才获准进入。批次间的保守工艺门槛需后续结合 CAD 逐条确认。独立供料有并行研究价值，当前尚无已验证的共享区并发动作。"""
motion_text = """每次已通过局部复测中，RA1 机械臂执行 2 条 MoveJ、0 条 MoveL，RA2 执行 5 条 MoveJ、9 条 MoveL，RA3 暂无已验证执行。MoveJ 负责接近、底盘转运和待机返回。MoveL 用于对位、抬升、放置、撤离和成品保持姿态搬运。

TCP 行程用 ≤2° 间隔的 MoveJ 正运动学估算及 MoveL 直线长度。关节累计量为命令端点的净位移绝对值累加，MoveL 内部反转不在此数。重复端点属于直线进退，现有返回待机是各自复测的一部分。完整流程建立后才能判断回待机动作能否合并。速度或加速度无证据时记 NA。"""
time_text = """仿真播放倍率 5。单条动作的仿真时钟含调用延迟，脚本墙钟含碰撞图和采样。动作估时取脚本实际设定的速度和加速度与分段路径，未计入等待、紧固和夹持的完整耗时。

Full Assembly Lead Time = Not Measured。完整装配周期、最长等待、利用率、拧紧时长和共享区占用均为 NA。局部动作分别校验复位，完整装配 Reset 仍由现有代码阻止。"""
plan = """## Minimum RL Implementation Plan

1. **Rule-Based Baseline**。先开发可重复 Reset 与初始指纹校验。随后把经验证的取放、送料、拧紧和异常退出登记为高层动作，通过统一事件驱动 StateStore 和 ZoneScheduler。收集完整基准周期和资源占用。
2. **DQN**。规则基准可复现后，用 Gymnasium 封装同一离散动作可用集合，训练依赖为 PyTorch 和 SB3。标准 DQN 需显式处理随机探索、选择最大 Q 和下一状态 TD 目标的掩码，实际派发再执行同一门禁。
3. **MaskablePPO**。安装匹配版本的 sb3-contrib，在环境提供 action_masks() 并使用 MaskableEvalCallback 和掩码评估。并行时每实例隔离副本和端口。官方 SB3 当前文档要求 Python 3.10+、PyTorch 2.8+，实施时固定兼容版本。

当前路径登记为空，完整 Episode 和无界面吞吐量均未测得。RoboDK 支持 -NOUI 官方参数。若多数决策点只有一个合法动作，先找可验证的提前送料或资源调度选择再训练。

参考 [Gymnasium](https://gymnasium.farama.org/api/env/) · [SB3 安装](https://stable-baselines3.readthedocs.io/en/master/guide/install.html) · [DQN](https://stable-baselines3.readthedocs.io/en/master/modules/dqn.html) · [MaskablePPO](https://sb3-contrib.readthedocs.io/en/master/modules/ppo_mask.html) · [RoboDK API](https://robodk.com/doc/en/RoboDK-API.html)。"""
write(reports/"Station_Audit_CN.md","# RoboDK 工作站审查\n\n"+station_text)
write(reports/"Task_Graph_Review_CN.md","# 装配任务与依赖\n\n"+task_text)
write(reports/"Motion_Review_CN.md","# 动作与行程审查\n\n"+motion_text+"\n\n"+path_table)
write(reports/"Baseline_Measurement_Status.md","# 仿真计时与基准\n\n"+timing_table+"\n\n"+time_text)
write(reports/"RL_Feasibility_Report_CN.md","# 强化学习准备评估\n\n"+plan)
write(reports/"Data_Collection_Summary_CN.md",f"""# 工作站改造与强化学习准备报告

新版工作站位于 {root}。使用 Launchers/Start_RoboDK_Offline.cmd 打开。

出料带外廓从 2580 mm 缩到 1200 mm。原交接点保留，空托盘与带预装产品模型的托盘均通过 830 mm 行程。三条 490 mm U 形导轨由一组支撑架承托，H3/H4/H5 分别承载 4、20、2 颗实际 CAD 螺丝。几何索引通过全部 26 个取料位，复测用移出库存模拟前一颗已取走。改造后复位状态仍在工作区内，恢复 5778 个碰撞配对后报告 0 对静态碰撞。装配机器人使用现有速度和目标进行局部复测，RA3 自动拾取、实际补料、夹持负载和紧固待验证。成品外部转运记录保留 66 对产品刚性内部接触供配合审查。

## 当前工作站

{station_text}

## 装配工序

{task_text}

## 运动审查

{motion_text}

{path_table}

## 测量结果

四类局部动作各重复 3 次，12 次通过。包括 RA1 夹爪、右带底盘 130 mm、FR5 底盘上台和 FR5 预装成品外部转运。三条螺丝轨和空载、带模型的出料托盘另有独立索引记录。

{timing_table}

{time_text}

## 动作空间与观察

拟用 23 个候选高层动作槽位，包括 9 个放置、6 个紧固批次、5 个送料索引、2 个出料步骤和 1 个有限等待。观察包含关节、TCP、工件和紧固进度、机器人忙闲、夹具、各轴、工具模式、共享区、碰撞及错误状态。动作门禁同时检查依赖、机器人和工具、就绪状态、互斥租约、路径证据和错误。详见 analysis 和 models。

{plan}
""")
write(audit/"environment/Python_RoboDK_Environment.md",f"""# 本机工作区

- VS Code 1.146.0 便携版和 Python 扩展已部署于 {root.parent/'Tools/VSCode'}。
- RoboDK 采集与复测使用 {root/'.venv/Scripts/python.exe'}，Python 3.10.10、robodk 5.6.8、NumPy 1.25.2。API 端口 20502。
- 离线数据处理使用 {audit/'environment/.venv-analysis/Scripts/python.exe'}。现阶段用标准库。

参考 [VS Code 便携模式](https://code.visualstudio.com/docs/setup/portable) · [Python 3.10.10](https://www.python.org/downloads/release/python-31010/)。""")
write(audit/"environment/RL_Development_Prerequisites.md","# 训练环境前置条件\n\n"+plan)
write(audit/"README_CN.md","""# 审查数据说明

从 reports/Data_Collection_Summary_CN.md 阅读结论。analysis/Assembly_Task_Graph.png 展示依赖主线，models/Task_Dependencies.csv 列全图边关系。

CSV 采用 UTF-8 BOM。矩阵、关节列表、资源和工件集合在单元格内用 JSON。变换采用 RoboDK 的 4×4 齐次矩阵，平移为 mm。六轴机械臂和工具角度为 °，移动轴与夹爪行程为 mm，时间为 s。NA 表示缺测或不适用。实时对象 Item ID 只在采集会话内有效。

raw_data 中按轮次保留原始回放结果。脚本墙钟与动作仿真时钟分别记录。Motion 事件的开始、结束来自阻塞 API，动作状态由调用推断。Robot_Targets.csv 包含从已执行动作和历史 GUI 指令提取的目标，当前 Station 中独立 Target Item 数量为零。图中紧固约束为保守待核实工艺，当前没有完整装配周期。

scripts 保留实际使用的采集、分析及离线几何验证脚本。几何重建脚本记录本轮搭建过程。重建前须从上一版布局重新复制。分析虚拟环境位于 environment/.venv-analysis，工作站 Python 环境位于工程根目录 .venv。
""")
print(json.dumps({"tasks":len(tasks),"replays":len(replays),"motion_rows":len(motions),"timings":timings},ensure_ascii=False))
