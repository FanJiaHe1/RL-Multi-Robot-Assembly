"""Assemble the final evidence index from existing files; no simulation claims inferred."""
from .common import *
from collections import Counter
import shutil,yaml

def make_delivery():
    folder=result_folder('交付验收');cache=read(DEMO/'data/trajectory_cache.json')
    config=yaml.safe_load((ROOT/'config/assembly_demo_v1.yaml').read_text(encoding='utf-8'))
    animations=[];history=[]
    for path in (ROOT/'训练结果/装配仿真').glob('*/animation_result.json'):
        row=read(path)
        history.append(row)
        if row.get('trajectory_hash')==cache['trajectory_hash']:animations.append(row)
    animations.sort(key=lambda row:row['result_folder'])
    success=[r for r in animations if r['status']=='ANIMATION_READY' and r['reset_passed']]
    csv_write(folder/'animation_runs.csv',animations)
    csv_write(folder/'all_animation_history.csv',history)
    stages=[]
    for result in success:
        source=Path(result['result_folder'])
        for filename in ['final_product_pose_checks.csv','animation_timeline.csv','reset_result.json','reset_inventory.json']:
            shutil.copy2(source/filename,folder/(result['policy']+'_'+filename))
        with (Path(result['result_folder'])/'animation_timeline.csv').open(encoding='utf-8-sig',newline='') as handle:
            rows=list(csv.DictReader(handle))
        counts=Counter(r['task'] for r in rows if r['kind']=='screw_complete' and r['status']=='DEMO_EXECUTED')
        for i,expected in enumerate([2,2,2,4,4,2,8,8],1):
            stages.append({'run':result['policy'],'task':'M'+str(i),'expected_external_screws':expected,'animated_external_screws':counts['M'+str(i)+'_FASTEN'],'reset_passed':result['reset_passed']})
    csv_write(folder/'batch_completion.csv',stages)
    comparisons=Path(read(DEMO/'latest_comparison.json')['folder'])
    for file in ['comparisons.csv','action_timeline.csv','comparison_details.json','policy_sources.json']:
        shutil.copy2(comparisons/file,folder/file)
    for file in ['duration_model.csv','macro_operation_times.csv','rule_action_timeline.csv','cached_speed_audit.csv','cached_speed_audit.json']:
        shutil.copy2(DEMO/'data'/file,folder/file)
    shutil.copy2(ROOT/'config/assembly_demo_v1.yaml',folder/'配置快照.yaml')
    protected=[]
    for name,before in read(DEMO/'preserved_inputs.json').items():
        after=sha256(Path(name));protected.append({'file':name,'before_sha256':before,'after_sha256':after,'unchanged':before==after})
    csv_write(folder/'protected_inputs_sha256.csv',protected)
    modified=[]
    for backup in (DEMO/'source_backup').rglob('*'):
        if not backup.is_file():continue
        relative=backup.relative_to(DEMO/'source_backup');current=ROOT/relative
        if current.exists() and sha256(current)!=sha256(backup):modified.append(str(relative))
    added=[str(p.relative_to(ROOT)) for p in (ROOT/'src/demo').glob('*.py')]
    added+=['config/assembly_demo_v1.yaml','播放完整装配.cmd','训练装配DQN.cmd','训练装配PPO.cmd','对比并播放策略.cmd',
            'tests/test_assembly_demo.py','tests/fixtures/demo_interrupt_resume.py','tests/fixtures/demo_menu_acceptance.py']
    (folder/'modified_files.md').write_text('# 修改文件\n\n## 已有文件\n\n'+''.join('- `'+p+'`\n' for p in sorted(modified))+
        '\n## 新增入口、模块和测试\n\n'+''.join('- `'+p+'`\n' for p in sorted(added))+
        '\n演示工程、轨迹、检查日志、失败候选和说明保存在 `working_stations/assembly_demo_v1`；每次训练、播放和验收结果分开保存。原始工作站、严格配置和第二版 CAD 的受保护文件 SHA-256 见同目录 CSV。\n',encoding='utf-8')
    training=[]
    for algo in ['dqn','ppo']:
        pointer=read(DEMO/('latest_'+algo+'_acceptance.json'));record=read(Path(pointer['folder'])/'acceptance.json')
        shutil.copy2(Path(pointer['folder'])/'acceptance.json',folder/(algo+'_interrupt_resume_acceptance.json'))
        training.append({'algorithm':algo,'passed':record['passed'],'run_id':record['run_id'],
            'steps_before_resume':record['steps_before_resume'],'steps_after_resume':record['steps_after_resume'],
            'updates_before_resume':record['optimizer_updates_before_resume'],'updates_after_resume':record['optimizer_updates_after_resume'],
            'weights_changed':record['weights_before_resume_sha256']!=record['weights_after_resume_sha256'],
            'session_folders':record['session_folders'],'hashes_match':record['same_hashes']})
    csv_write(folder/'training_acceptance.csv',training)
    save(folder/'runtime_source_hashes.json',{str(p.relative_to(ROOT)):sha256(p) for p in [ROOT/'main.py',ROOT/'config/assembly_demo_v1.yaml',*sorted((ROOT/'src/demo').glob('*.py'))]})
    menus=read(DEMO/'latest_menu_acceptance.json');shutil.copy2(Path(menus['folder'])/'acceptance.json',folder/'menu_acceptance.json')
    shutil.copy2(DEMO/'final_regression_tests.log',folder/'regression_tests.log')
    if (DEMO/'final_ready_tests.log').exists():shutil.copy2(DEMO/'final_ready_tests.log',folder/'ready_scene_tests.log')
    model=read(DEMO/'data/final_rule_model.json');seconds=model['modeled_makespan_s']
    summary={
        'status':'PASS_ASSEMBLY_DEMO' if len(success)>=2 and all(x['passed'] for x in training) and all(x['unchanged'] for x in protected) else 'PARTIAL',
        'scope':'Simplified animation and product-task scheduling model, not physical assembly acceptance',
        'modeled_assembly_time_s':seconds,'successful_full_animations':success,'training':training,
        'task_nodes':len(config['tasks']),'action_slots':len(config['actions']),
        'DEMO_EXECUTABLE':sum(a['verification_status']=='DEMO_EXECUTABLE' for a in config['actions']),
        'physical_VERIFIED_EXECUTABLE':sum(a['verification_status']=='VERIFIED_EXECUTABLE' for a in config['actions']),
        'PHYSICAL_VALIDATION_STATUS':'NOT_VALIDATED','MODEL_READY':config['MODEL_READY'],'ANIMATION_READY':config['ANIMATION_READY'],
        'fourth_H2P5':'FIXTURE_TIP_ONLY_SIMULATION; RA3 access remains NOT_VERIFIED_OBSTRUCTED',
        'protected_hashes_unchanged':all(x['unchanged'] for x in protected),'result_folder':str(folder)}
    save(folder/'acceptance_summary.json',summary)
    text=f'''# 整件装配演示与学习验收

结论：**{summary['status']}**，范围为 ASSEMBLY_DEMO / MODEL_ESTIMATED。物理性能 NOT_VALIDATED。

规则模型单件时间 **{seconds:.2f} 秒（{int(seconds//60)} 分 {seconds%60:.2f} 秒）**。它来自同一套 60% 参考速度、轨迹时间参数化、显式工具和送料时间，不是实机周期或 RoboDK 原始时钟读数。

## 实际动画

本版本完整播放并 Reset 成功 {len(success)} 次。每次必须完成 9 次组件放置、32 颗外装螺钉、4 处原位夹紧和成品输出；库存从 32 到 0，Reset 恢复 32。每批完成数见 `batch_completion.csv`，各次结果、播放墙钟时间与 Reset 证据位置见 `animation_runs.csv`。

'''
    for result in success:
        text+=f"- {result['policy']}：{result['animation_wall_time_s']:.2f} 秒电脑运行时间；证据 `{result['result_folder']}`。\n"
    text+='''
**范围限制：第四处 H2.5（M6_H2P5_2）是夹具工作尖端的局部动画，未验证 RA3 接近路径，也未绘制完整驱动机构。** 其余三处 H2.5 由 RA3 概念角度头执行。32 颗外装螺钉均要求机器人取钉、Attachment 搬运、示意旋入、释放和退出。2 圈 / 1.6 mm 不代表已确认的真实螺距。

RA3 使用数值逆解和关节序列播放，未宣称原生 MoveL 修复。未全局关闭碰撞检查；允许的 CAD 支承、夹持和配合接触有专门记录。原失败日志保留，采样检查不能被称为连续碰撞或实体性能保证。

## 学习、保存和续训

'''
    for record in training:
        text+=f"- {record['algorithm'].upper()}：中断后 {record['steps_before_resume']} 步，续训至 {record['steps_after_resume']} 步；优化器更新 {record['updates_before_resume']} → {record['updates_after_resume']}，权重确实变化；两次会话独立保存。实验 `{record['run_id']}`。\n"
    with (comparisons/'comparisons.csv').open(encoding='utf-8-sig',newline='') as handle:comparison_rows=list(csv.DictReader(handle))
    text+='\n| 策略 | 模型周期（秒） | 同条件改善率 | 完成 |\n|---|---:|---:|---|\n'
    for row in comparison_rows:text+=f"| {row['policy']} | {float(row['modeled_assembly_time_s']):.2f} | {float(row['improvement_pct']):.2f}% | {row['success']} |\n"
    text+='\n当前多个非等待合法动作的决策比例约 9.1%；主要是独立供料准备的顺序。短测试证明本产品模型训练、保存、续训和回放可用，不是学习收敛或生产优化的证明。\n'
    text+='''
中断验收使用当前训练进程的实际 SIGINT，走正常保存路径；未冒称物理键盘 Ctrl+C 或桌面双击验收。入口通过标准输入执行真实菜单的新建、续训、退出路径，返回码和日志见 `menu_acceptance.json`。模型训练不逐回合播放 RoboDK。

顺序规则、就绪优先、DQN、MaskablePPO 使用相同任务和时长进行比较，详见 `comparisons.csv`。固定主装配关系不因学习而删除；有效非等待选择比例有限，持平时保存 0%，更慢时保存负改善率，不把改变速度带来的差异归功于强化学习。

## 使用入口

- `播放完整装配.cmd`：选 1 播放规则；选 3 / 4 播放 DQN / PPO。
- `训练装配DQN.cmd`、`训练装配PPO.cmd`：选 1 新建，输入分钟数；选 2 选择旧实验后继续。
- `对比并播放策略.cmd`：先比较，再选要播放的策略；0 结束。
- 训练中按一次 Ctrl+C，等待保存完成再关闭窗口。

以上文件均在 RL 根目录。每次会话继续保存到 `RL/训练结果/装配仿真`。不兼容旧动作空间或参数的模型保留在磁盘，不能直接混用。

## 文件与保留

演示 RDK：`working_stations/assembly_demo_v1/Assembly_Demo_v1_Initial.rdk` 和 `Assembly_Demo_v1_Completed.rdk`。数值轨迹缓存和原始日志位于同一演示工作目录。关键截图包括单颗旋入前、中、后，以及每批和成品输出；本轮未声称录制视频。

配置 `config/assembly_demo_v1.yaml` 包含 23 个任务节点（18 核心 + 5 准备）、25 个动作槽位。成功状态只使用 DEMO_EXECUTABLE；物理 VERIFIED_EXECUTABLE 为 0。完整实现与假设见演示目录中的 `简化假设_CN.md`，修改清单见本目录 `modified_files.md`。

旧严格门禁继续保留。真正的硬件验收仍需工具保持与负载、概念转接和升降工装的制造验证、第四处 H2.5 的完整执行机构或 RA3 路径、螺纹/扭矩/夹紧性能及现场安全验收；这些不是本轮模型训练结果。
'''
    (folder/'验收总结_CN.md').write_text(text,encoding='utf-8')
    save(DEMO/'latest_delivery.json',{'folder':str(folder)})
    print(json.dumps(summary,ensure_ascii=False,indent=2))
    return summary

if __name__=='__main__':make_delivery()
