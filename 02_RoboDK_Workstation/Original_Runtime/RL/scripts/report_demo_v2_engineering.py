"""Summarize actual engineering artifacts, including rejected candidates."""
from pathlib import Path
import sys,json,csv,hashlib,collections
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from src.demo_v2.common import DEMO,read,save,csv_write,sha256
from src.envs.assembly_env import AssemblyEnv
from src.training.evaluate import rollout

def run():
    folder=Path(read(DEMO/'data/session_root.json')['result_folder']);cache=read(DEMO/'data/trajectory_cache.json');stages=read(folder/'工程阶段.json');accepted=read(folder/'model_acceptance.json')
    e=AssemblyEnv('assembly_demo_v2_900s',root=ROOT);r=rollout(e);resource=[]
    for robot,active in r['robot_active_s'].items():resource.append({'robot':robot,'macro_reserved_s':active,'unreserved_s':r['process_time_s']-active,'note':'Resource occupation is not continuously measured joint activity'})
    csv_write(folder/'engineering/Robot_Resource_Times.csv',resource)
    route=[]
    for name,a in {**cache['actions'],**cache['alternatives']}.items():
        starts={};ends={};payload=[];tool=[]
        for op in a['ops']:
            if op['kind'] in ['motion','axis']:starts.setdefault(op['axis'],op['qs'][0]);ends[op['axis']]=op['qs'][-1]
            if op['kind'] in ['attach','release']:payload.append(op)
            if op['kind'] in ['tool','concept_tool']:tool.append(op)
        signature={'macro':name,'scene_sha256':sha256(DEMO/'working_stations/immutable/Group14_3Robot_Repaired.rdk'),'layout_sha256':cache['layout_sha256'],'start_joints':starts,'end_joints':ends,'tool_operations':tool,'payload_transitions':payload,'task_prefix':a.get('contact_task',name),'profile_hash':hashlib.sha256(json.dumps(a['ops'],sort_keys=True).encode()).hexdigest()}
        route.append({'macro':name,'cache_key':hashlib.sha256(json.dumps(signature,sort_keys=True).encode()).hexdigest(),'signature':signature,'duration_s':a['duration_s'],'entry_guard':'Exact actual axis joints checked within 0.1 deg/mm; actual Attachment world pose within 1 mm/1 deg; task graph and inventory gates before dispatch'})
    save(folder/'engineering/Route_Cache_Keys.json',route)
    scope_dir=DEMO/'working_stations/replay/Project/integrated_repair/data';scope=[]
    for p in scope_dir.glob('Scoped_Map_*.json'):
        if not any(token in p.name for token in ['direct_after_retract','feeder_with_retracted','upper_clearance','short_pick','short_carry','short_upper','retained_home']):continue
        d=read(p);scope.append({'file':str(p),'sha256':sha256(p),'label':d.get('label'),'enabled_pairs':d.get('enabled_pairs'),'full_scene_prerequisite_collisions':d.get('full_scene_prerequisite_collisions'),'global_collision_on':d.get('global_collision_on'),'invariant_violations':d.get('invariant_violations'),'exit_exception':d.get('exit_exception')})
    csv_write(folder/'engineering/Scoped_Collision_Evidence.csv',scope)
    with (folder/'各螺钉分段耗时.csv').open(encoding='utf-8-sig') as f:screws=list(csv.DictReader(f))
    local=[float(x['local_fastening_s']) for x in screws]
    worst=sorted(cache['actions'].items(),key=lambda x:x[1]['duration_s'],reverse=True)[:6]
    body=f'''# V2 工程改进与剩余瓶颈

当前完整规则模型周期 {r['modeled_makespan_s']:.6f} 秒。900 秒目标尚未达到，差 {r['modeled_makespan_s']-900:.6f} 秒。相对 V1 的1657.323097秒缩短 {(1657.3230970751513-r['modeled_makespan_s'])/1657.3230970751513*100:.3f}%。这是工程变化，不是强化学习收益。

## 已落实

- 独立 V2、端口20508、工作副本、旧站和 v1 保护清单均保留；上传配置包四份文件与本机 v1 哈希一致。
- 模型参考70%：关节70 deg/s、自由转移210 mm/s、接触附近35 mm/s、主轴420 rpm；沿用原100/300/50/600参考，没有提高参考最大值。关节加速度180 deg/s²、TCP加速度300 mm/s²不变。不是厂家额定速度。
- 省掉 {accepted['removed_intermediate_homes']} 次中间Home，保留批次末尾安全等待位和碰撞不通过时的原路径。新连接从实际退刀末态开始，供料索引在该状态下另外采样检查。
- 省掉 {accepted['unchanged_tool_operations_removed']} 次相同工具配置的重复操作；真实H3/H4/H5及概念工具改变仍有非零时间。
- 取钉和对孔的部分80mm接近改为20mm等待位之间的已检查短转移。碰撞候选保留日志且未纳入动作库。没有移动料槽、改变CAD尺寸或最终装配位姿。
- RA1/RA2保留已接受抓取姿态，改进自由转移/接触段速度及连续时间参数化；未声称找到额外经过验证的抓取姿态。
- 原轨迹并未逐采样点停起。实际问题是每宏分段的全程最坏导数界较保守，以及不少自由抬升整段沿用接近速度。新的前后向路径速度计算保留抓取、接触、释放和必要工装停点；逐段数值复核速度/加速度并留1.5%时长余量。
- 动画全部使用相同缓存曲线及时间参数化；显示倍率5只是观看倍率。GUI刷新、日志、API延迟不计工艺时间。
- 螺旋旋转与进给共用路径进度，同步段只计一次。2圈/1.6mm仍为SIMULATION_ONLY，不代表实测螺距、扭矩或预紧力。

32颗局部拧紧最大 {max(local):.6f} 秒，合计 {sum(local):.6f} 秒；包含最后近孔对准、同步插入、释放，不含取送钉。所有被排除的输送和运动仍计入完整周期。四处H2.5仍保留，其中第四处是夹具局部驱动头概念，RA3该点路径未获严格验证。

## 工程阶段

V1：{stages['V1_s']:.6f}s；只改70%参考的V2-Speed：{stages['V2_Speed_s']:.6f}s。
第一轮几何捷径配全段保守速度界：{stages['V2_Path_quintic_bound_s']:.6f}s；连续局部速度参数化：{stages['V2_Path_before_short_s']:.6f}s；短接近路径后：{stages['V2_Path_s']:.6f}s。
没有把总周期整体乘系数，也没有删除送料/换刀/取钉/出料时间。各阶段相互有耦合，不能把独立估算节省项机械相加。

## 决策与训练意义

23个任务节点，29个离散动作槽位，其中4组真实路线选择（M1/M5/M7/M8）：直接过渡，或先增加40mm上方净空再过渡。每条都有真实关节路径、带料状态、起止姿态、模型时间和采样碰撞记录。主装配顺序和中央区互斥保持。
固定规则并未故意选慢路；4组均采用较快的已检查路线。30个随机合法序列周期覆盖 {accepted['minimum_observed_s']:.6f}–{accepted['maximum_observed_s']:.6f}s。该数字是本次有限检查范围，不宣称是任意布局、抓取与路径的最优下界。
同批螺钉继续使用已接受次序，未凭孔距重排；每颗仍回供料位，料槽索引/螺钉身份也不互换。其他次序需要重新验证实际连接轨迹及工艺次序，暂不放进训练动作库。
本冻结模型的较快规则方案已是各现有独立路线组的较快组合，因此训练目标主要是学习合法选择和复现规则水平；不能指望仅靠这四组路线把1180秒变成900秒。按用户授权仍执行总10小时、多种子稳定性实验，收益可能为0或负值。

## 尚需工程改变

RA3宏占用 {r['robot_active_s']['RA3']:.3f}s，RA1 {r['robot_active_s']['RA1']:.3f}s，RA2 {r['robot_active_s']['RA2']:.3f}s。这里是宏资源占用，不是连续关节活动实测时间。
要进一步达到900秒，需要另一个版本验证更近的取钉布局、更短的带姿态转移、更多可靠抓取姿态，或有联合路径证据的准备动作重叠；目前未取消中央区资源锁来制造并行。
'''
    body+='\n当前最慢宏：\n'+''.join(f"- {name}：{a['duration_s']:.3f} 秒。\n" for name,a in worst)
    body+='\n碰撞证据是课程级离散采样、已声明正常装配接触例外和实际回放端点检查；不是实机安全认证。1mm仅用于定位/释放误差，不是允许任意穿模。独立失败日志 engineering_01/02 与被拒绝候选仍在工作副本。\n'
    (folder/'工程改进说明_CN.md').write_text(body,encoding='utf-8')
    changed=[];backup=DEMO/'shared_before'
    for p in backup.rglob('*'):
        if p.is_file():
            target=ROOT/p.relative_to(backup)
            if target.exists() and sha256(target)!=sha256(p):changed.append(str(target.relative_to(ROOT)))
    changed+=['src/demo_v2/（独立新增模块）','overnight_runner.py','config/assembly_demo_v2_900s.yaml','config/assembly_demo_v2_900s/','开始夜间优化与训练.cmd','查看夜间状态.cmd','请求停止夜间训练.cmd','tests/test_demo_v2.py','tests/test_acceptance.py','scripts/prepare_demo_v2.py','scripts/report_demo_v2_engineering.py']
    (folder/'修改文件清单.md').write_text('# 修改文件\n\n'+''.join('- '+x+'\n' for x in changed)+'\n旧站、v1场景配置、v1轨迹与原训练模型未覆盖。共享文件原副本见 working_stations/assembly_demo_v2_900s/shared_before。\n',encoding='utf-8')
    print('Engineering report written',folder)
if __name__=='__main__':run()
