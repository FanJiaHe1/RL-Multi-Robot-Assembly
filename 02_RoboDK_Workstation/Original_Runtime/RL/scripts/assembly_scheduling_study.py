"""Reproducible research orchestration; reuses the unchanged assembly model and learners."""
from pathlib import Path
import argparse, csv, hashlib, itertools, json, shutil, sys, time
from datetime import datetime
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
for stream in (sys.stdout, sys.stderr):
    if hasattr(stream, 'reconfigure'):
        stream.reconfigure(encoding='utf-8', errors='replace')
from src.demo.common import DEMO, csv_write, read, save, sha256
from src.envs.assembly_env import AssemblyEnv
from src.training.evaluate import rollout


def current_study(value=None):
    return Path(value) if value else Path((ROOT/'.cache/current_scheduling_study.txt').read_text(encoding='utf-8').strip())


def publish(study, name):
    source = study/name
    target = ROOT/'reports'/name
    target.parent.mkdir(exist_ok=True)
    if target.exists():
        backup = study/'previous_reports'/name
        backup.parent.mkdir(exist_ok=True)
        if not backup.exists():
            shutil.copy2(target, backup)
    shutil.copy2(source, target)


def analyze(study):
    import yaml
    from src.training.checkpointing import hashes
    env = AssemblyEnv('assembly_demo_v1', root=ROOT)
    baseline = rollout(env)
    baseline_events = list(env.action_events)
    baseline_time = baseline['modeled_makespan_s']
    actions = env.actions
    hashes_by_algorithm = {k: hashes(env, yaml.safe_load((ROOT/'config'/v).read_text(encoding='utf-8')))
                           for k,v in [('masked_dqn','dqn.yaml'),('maskable_ppo','ppo.yaml')]}
    protected = read(DEMO/'preserved_inputs.json')
    protected.update({str(ROOT/'config/assembly_demo_v1.yaml'): sha256(ROOT/'config/assembly_demo_v1.yaml'),
                      str(DEMO/'data/trajectory_cache.json'): sha256(DEMO/'data/trajectory_cache.json')})
    checks = [{'path': p,'expected_sha256': h,'actual_sha256':sha256(Path(p))} for p,h in protected.items()]
    assert all(x['expected_sha256']==x['actual_sha256'] for x in checks)
    csv_write(study/'Protected_Inputs_Before.csv', checks)
    save(study/'study_manifest.json', {'created_at':datetime.now().astimezone().isoformat(),
        'scenario':'assembly_demo_v1','seeds':[7,17,27],'wall_budget_s_per_seed':300,
        'hashes':hashes_by_algorithm,'protected_inputs':protected,
        'baseline_makespan_s':baseline_time,'physical_validation':'NOT_VALIDATED',
        'budget_note':'5 minutes per seed including in-session evaluations/saves; PPO exits after a complete rollout update. Startup/final export are reported separately.'})
    snapshot=study/'config_snapshot';snapshot.mkdir(exist_ok=True)
    for name in ['assembly_demo_v1.yaml','dqn.yaml','ppo.yaml','evaluation.yaml']:
        shutil.copy2(ROOT/'config'/name,snapshot/name)
    env.reset()
    initial = [int(x) for x in np.flatnonzero(env.action_masks())]
    assert len(initial)==5 and all(actions[i]['kind']=='supply' for i in initial)
    rows, audits, traces = [], [], []
    for index, order in enumerate(itertools.permutations(initial)):
        env.reset();trace=[]
        for aid in order:
            mask=env.action_masks();legal=[int(x) for x in np.flatnonzero(mask)]
            assert set(legal)==set(order[len(trace):])
            if index==0:
                audits.append({'decision':len(trace)+1,'model_time_s':env.state.time,'legal_ids':legal,
                               'legal_names':[actions[x]['name'] for x in legal],'nonwait_count':len(legal)})
            assert mask[aid]
            env.step(aid);trace.append(aid)
        while not env._done:
            legal=[int(x) for x in np.flatnonzero(env.action_masks())]
            assert len(legal)==1, ('unexpected remaining branch', legal)
            aid=legal[0]
            if index==0:
                audits.append({'decision':len(trace)+1,'model_time_s':env.state.time,'legal_ids':legal,
                               'legal_names':[actions[x]['name'] for x in legal],
                               'nonwait_count':sum(actions[x]['kind']!='wait' for x in legal)})
            env.step(aid);trace.append(aid)
        m=env.metrics();assert m['success'] and m['screws_completed']==32
        rows.append({'method':'exhaustive_all_legal','schedule_id':index,'seed':None,'supply_order':list(order),
                     'success':m['success'],'model_makespan_s':m['modeled_makespan_s'],
                     'improvement_pct':100*(baseline_time-m['modeled_makespan_s'])/baseline_time})
        traces.append(trace)
    for method,seeds in [('baseline_fixed',[101]),('baseline_ready_priority',[101]),('random_valid',list(range(100)))]:
        for seed in seeds:
            result=rollout(env,method,seed)
            rows.append({'method':method,'schedule_id':None,'seed':seed,'supply_order':result['action_trace'][:5],
                         'success':result['success'],'model_makespan_s':result['modeled_makespan_s'],
                         'improvement_pct':100*(baseline_time-result['modeled_makespan_s'])/baseline_time})
    assert max(x['model_makespan_s'] for x in rows)-min(x['model_makespan_s'] for x in rows)<1e-9
    # The action DAG includes material preparation and sequential children of OUTPUT.
    work={a['action_id']:a for a in actions if a['kind']!='wait'}
    task_actions={tid:[i for i,a in work.items() if a['task_id']==tid] for tid in env.graph.tasks}
    producers={m:i for i,a in work.items() for m in a['end_state'].get('materials_ready',[])}
    deps={i:set(a.get('after_actions',[])) for i,a in work.items()}
    for i,a in work.items():
        for tid in env.graph.tasks[a['task_id']].get('predecessors',[]):deps[i].update(task_actions[tid])
        deps[i].update(producers[m] for m in a['start_state_requirements'].get('materials',[]))
    durations={i:env.registry.duration(i) for i in work};order=[];early={}
    while len(order)<len(work):
        ready=[i for i in work if i not in order and deps[i]<=set(order)]
        assert ready,'cycle'
        for i in ready:
            early[i]=max((early[j]+durations[j] for j in deps[i]),default=0)
            order.append(i)
    bound=max(early[i]+durations[i] for i in work)
    assert abs(bound-baseline_time)<1e-8
    successors={i:[j for j in work if i in deps[j]] for i in work};late={}
    for i in reversed(order):late[i]=min((late[j] for j in successors[i]),default=bound)-durations[i]
    critical=[{'action_id':i,'task_id':work[i]['task_id'],'name':work[i]['name'],'predecessor_action_ids':sorted(deps[i]),
               'duration_s':durations[i],'earliest_start_s':early[i],'earliest_finish_s':early[i]+durations[i],
               'latest_start_s':late[i],'slack_s':max(0,late[i]-early[i]),'critical':abs(late[i]-early[i])<1e-8,
               'share_of_product_cycle_pct':100*durations[i]/bound,'reserved_resources':work[i]['reserved_resources'],
               'evidence_level':'MODEL_ESTIMATED'} for i in order]
    resources=sorted(set(r for a in work.values() for r in a['reserved_resources']))
    occupancy=[{'resource':r,'reserved_macro_s':sum(e['end_process_s']-e['start_process_s'] for e in baseline_events if r in e['resources']),
                'cycle_s':bound,'note':'Macro resource reservation; not measured joint-motion time'} for r in resources]
    csv_write(study/'Critical_Path.csv',critical);csv_write(study/'Alternative_Schedules.csv',rows)
    csv_write(study/'Decision_Choices.csv',audits);csv_write(study/'Resource_Occupancy.csv',occupancy)
    csv_write(study/'Rule_Based_Animation_Timeline.csv',baseline_events)
    save(study/'exhaustive_legal_traces.json',traces);save(study/'baseline_metrics.json',baseline)
    global_lock=[a['name'] for a in actions if 'WorkcellMotion' in a['reserved_resources']]
    assert not global_lock
    summary={'CURRENT_SCHEDULING_HEADROOM':0,'exhaustive_legal_schedules':len(traces),'random_schedules':100,
             'theoretical_lower_bound_s':bound,'baseline_makespan_s':baseline_time,'all_legal_schedules_equal':True,
             'nonwait_choice_decisions':4,'total_decisions':len(baseline['action_trace']),
             'workcellmotion_locked_actions':global_lock,'new_parallel_scenario_created':False}
    save(study/'scheduling_analysis.json',summary)
    top=sorted(critical,key=lambda x:x['duration_s'],reverse=True)[:5]
    text=f'''# 整件装配调度空间分析\n\nCURRENT_SCHEDULING_HEADROOM = 0\n\n场景 assembly_demo_v1，23 个任务节点、25 个动作槽位；9 放置、32 外装螺钉、4 处简化夹紧、完整出料。模型速度 60%，配置未修改，物理性能 NOT_VALIDATED。\n\n## 完整搜索与下界\n\n同一 Action Mask 下穷举全部 {len(traces)} 条合法动作序列，另运行固定规则、就绪优先规则及 100 个随机合法序列，全部成功且周期均为 {bound:.12f} s。\n\n初始 SUPPLY_A、SUPPLY_B、SUPPLY_H3、SUPPLY_H4、SUPPLY_H5 分属独立资源，均在 t=0 启动，t=0.5 s 完成。五个派发顺序有 5! = 120 种；第 1–4 个决策各有 5/4/3/2 个非等待动作，第 5 个只剩一个。后续每次掩码严格只允许一个动作，包括必要的事件推进 WAIT。因此本次穷举覆盖全部合法调度，不只是抽样或束搜索。WAIT 在存在任何非等待动作时被屏蔽，也没有另加 0.001 s 等待时间。\n\n44 个决策中 4 个具有多选项，比例 9.0909%；这些选项都不改变启动时间。影响周期的调度选择数为 0。\n\n按真实材料前置、任务依赖及 OUTPUT 子动作依赖构造动作 DAG，最早完成下界为 {bound:.12f} s。其等于 0.5 s 材料就绪 + 19 个必需运动宏的串行和。规则已达到下界，且所有资源约束均满足，因此可改善余量严格为 0 s。不能将不同供料排列或奖励波动称为周期改善。\n\n## 关键路径和占用\n\n完整计算见 Critical_Path.csv（含材料依赖、最早/最晚时间和浮动），Resource_Occupancy.csv。宏动作内部的送料、换型、取钉、运动已经计入宏时长，不能再次相加。\n\n耗时最大的工序：\n'''+''.join(f"- {x['name']}：{x['duration_s']:.3f} s，整件周期的 {x['share_of_product_cycle_pct']:.2f}%。\n" for x in top)+'''\n机器人 active/wait 是资源被宏动作占用/未占用时间；不是实测关节持续运动时间。送料轴 active 来自模型缓存，机器人等送料的独立时间尚需分段解释，不把未知项填零。能耗 NA。\n\n## 并行准备审查\n\n当前 25 个动作均未使用 WorkcellMotion 全局锁。五个供料“就绪”步骤已并行，它们是 0.5 s 概念控制器就绪，不等于全部实际送料已经发生。真实送料索引及工具切换仍封装在放置/紧固宏中。中央共享区和 Fixture 的整宏占用，加上放置→紧固→下一组件的工艺链，限制宏间交叠。仅删除锁不会消除工艺前置，也不构成安全并行证据。\n\n已有几何路径证据在单宏执行、其他机器人 HOME/指定静止状态下成立；没有覆盖两个独立运动同时推进的联合位姿、持件状态和工具模式变更。宏内部准备阶段可作为下一轮拆分候选，但本轮不将单路径证据推断为并行安全，也不创建未经验证的 assembly_demo_schedule_v2。详细可拆分时间和证据审查另见 Parallel_Preparation_Review_CN.md。\n\n## 训练决策\n\n执行用户确认的首轮预算：每种算法 3 个训练随机种子 × 5 分钟；不同种子仅衡量本固定场景的学习差异，不是独立泛化场景。首轮后若仍为相同周期，按情况 C 停止追加 20 分钟；不修改任务图、时长或奖励制造收益。\n'''
    (study/'Scheduling_Opportunity_Analysis_CN.md').write_text(text,encoding='utf-8')
    for name in ['Scheduling_Opportunity_Analysis_CN.md','Critical_Path.csv','Alternative_Schedules.csv']:publish(study,name)
    env.close();print(json.dumps(summary,ensure_ascii=False),flush=True)


def train_queue(study):
    import yaml
    from src.training.train import train,resume
    from src.training.checkpointing import find_run,hashes,load_checkpoint
    manifest=read(study/'study_manifest.json')
    prior={'dqn':'masked_dqn_20261115T222741_61fc42','ppo':'maskable_ppo_20261115T222750_5cff08'}
    jobs=[]
    for algo in ['dqn','ppo']:
        for seed in [7,17,27]:
            jobfile=study/f'train_{algo}_{seed}.json'
            if jobfile.exists() and read(jobfile).get('status')=='completed':
                jobs.append(read(jobfile));continue
            env=AssemblyEnv('assembly_demo_v1',root=ROOT)
            expected=hashes(env,yaml.safe_load((ROOT/'config'/f'{algo}.yaml').read_text(encoding='utf-8')))
            algorithm='masked_dqn' if algo=='dqn' else 'maskable_ppo'
            assert expected==manifest['hashes'][algorithm];env.close()
            resumed=False;before_steps=0;before_episodes=0;before_updates=0
            if seed==7:
                olddir=find_run(ROOT,prior[algo]);old=read(olddir/'run.json')
                payload=load_checkpoint(olddir/'checkpoints/latest.pt',expected)
                assert old['scenario']=='assembly_demo_v1' and old['seed']==7
                backup=study/'resume_sources'/prior[algo];backup.mkdir(parents=True,exist_ok=True)
                for file in ['run.json','checkpoints/latest.pt','checkpoints/best.pt']:
                    dst=backup/file;dst.parent.mkdir(exist_ok=True)
                    if not dst.exists():shutil.copy2(olddir/file,dst)
                before_steps=old['global_steps'];before_episodes=old['episodes'];before_updates=old['gradient_updates'];resumed=True
            save(study/'training_status.json',{'status':'running','algorithm':algo,'seed':seed,'wall_budget_s':300,'started_at':datetime.now().astimezone().isoformat()})
            began=time.perf_counter()
            print(f'RESEARCH_JOB_START {algo} seed={seed} seconds=300 resumed={resumed}',flush=True)
            out=resume(ROOT,prior[algo],minutes=5) if resumed else train(ROOT,algo,'assembly_demo_v1',minutes=5,seed=seed)
            session=out['last_session'];row={'status':'completed','algorithm':algorithm,'seed':seed,'run_id':out['run_id'],
                'resumed':resumed,'budget_s':300,'process_wall_s':time.perf_counter()-began,
                'training_wall_s':session['train_wall_s'],'session_wall_s':session['session_wall_s'],
                'eval_wall_s':session['eval_wall_s'],'checkpoint_wall_s':session['checkpoint_wall_s'],
                'steps_added':out['global_steps']-before_steps,'total_timesteps':out['global_steps'],
                'episodes_added':out['episodes']-before_episodes,'episodes':out['episodes'],
                'updates_added':out['gradient_updates']-before_updates,'optimizer_updates':out['gradient_updates'],
                'result_folder':out['result_folder'],'session_id':session['session_id'],
                'checkpoint_path':session['checkpoint_path'],'stop_reason':session['stop_reason'],'hashes':out['hashes']}
            save(jobfile,row);jobs.append(row);csv_write(study/'Training_Sessions.csv',jobs)
            print('RESEARCH_JOB_DONE '+json.dumps(row,ensure_ascii=False),flush=True)
            if session['stop_reason'].startswith('user_interrupt'):
                row['status']='interrupted';save(jobfile,row)
                save(study/'training_status.json',{'status':'interrupted','run_id':out['run_id'],
                    'resume_command':f'"{sys.executable}" "{ROOT / "main.py"}" resume --run-id {out["run_id"]} --minutes 5'})
                raise SystemExit(130)
    save(study/'training_status.json',{'status':'completed','jobs':len(jobs)})


def review_preparation(study):
    cache=read(DEMO/'data/trajectory_cache.json');rows=[];groups={};homes=[]
    for name,action in cache['actions'].items():
        elapsed=0.
        for index,op in enumerate(action['ops']):
            kind=op['kind'];duration=op['duration_s'];groups[kind]=groups.get(kind,0)+duration
            if kind in ['axis','tool','concept_tool']:
                group=('component_infeed' if op.get('axis','').startswith('Conveyor_') and name!='OUTPUT_CONVEY'
                       else 'screw_infeed' if op.get('axis','').startswith('Screw_')
                       else 'product_output' if name=='OUTPUT_CONVEY' else 'tool_selection' if kind=='tool' else 'concept_tool_exchange')
                rows.append({'macro':name,'operation_index':index,'kind':kind,'category':group,
                    'axis':op.get('axis'),'tool_mode':op.get('mode'),'operation':op.get('label'),
                    'duration_s':duration,'macro_local_start_s':elapsed,
                    'start_joints':op.get('qs',[None])[0],'end_joints':op.get('qs',[None])[-1],
                    'existing_evidence':'SEQUENTIAL_MACRO_ONLY','concurrent_motion_validated':False,
                    'approved_cycle_reduction_s':None})
            elapsed+=duration
        assert abs(elapsed-action['duration_s'])<1e-8
        motion=[o for o in action['ops'] if o['kind']=='motion']
        if motion:
            end=motion[-1]
            homes.append({'macro':name,'robot':end['robot'],'last_motion_label':end['label'],
                          'waiting_joints_deg':end['qs'][-1],
                          'evidence':'Endpoint in sequential cached macro; not a swept-volume clearance certificate for concurrent motion'})
    totals={category:sum(x['duration_s'] for x in rows if x['category']==category) for category in sorted({x['category'] for x in rows})}
    serialized_feed=totals['component_infeed']+totals['screw_infeed']
    save(study/'preparation_metrics.json',{'categories_s':totals,'operation_kinds_s':groups,
        'serialized_infeed_wait_s':serialized_feed,'initial_readiness_wait_s':0.5,
        'possible_parallel_saving_s':None,'new_parallel_scenario_created':False})
    csv_write(study/'Preparation_Operations.csv',rows);csv_write(study/'Waiting_Pose_Evidence.csv',homes)
    body=f'''# 独立准备与并行证据审查\n\n结论：当前 v1 无周期优化余量；本轮未创建 v2。宏内准备可作为后续验证对象，但本轮已有路径证据不足以认定同步运动安全。未删除共享区互斥、未改动速度或必需装配依赖。\n\n## 已有时间依据\n\n从原 trajectory_cache.json 逐项提取，未重新计时或修改缓存。每项见 Preparation_Operations.csv。\n\n'''
    for name,seconds in totals.items():body+=f'- {name}：{seconds:.9f} s。\n'
    body+=f'''\n这些数值是已经计入 1657.323097 s 的顺序操作时间。其总和不是可保证节省量；尤其产品输出不能在完成产品前开始，H2.5 概念换装存在工艺顺序，某些重复批头选择仍按 v1 既定模型计时。不得删除这些时间来美化同场景结果。\n\n现有宏内部机器人静止等待送料轴执行的模型时间合计 {serialized_feed:.9f} s；另有起始就绪 0.5 s。送料轴实际停机/排队等待未独立测量，记 NA。各轴 inactive = 总周期 − 建模 active 另列，仅表示未运动时间，不等价缺料等待。\n\n## A 左右零件送料\n\nplacement() 在宏开头先执行输送索引，再运行抓取接近。提前索引理论上可避开部分宏内等待，但整条带会同时带动仍附着的待装组件。已有规划在当时装配状态与其他机器人静止时检查了整条带，未覆盖另一机器人持件转移时的所有联合姿态。必须核查上一件已经脱离、下一件不会越位、跨宏轴位置契约以及两条运动的联合碰撞，才能拆分为独立供料。\n\n## B 螺钉供料\n\nscrew_one() 顺序为轨道索引→批头选择→RA3 接近→取钉→装配→退回 HOME。存在逐颗提前索引的研究空间，但螺钉尚未脱离料槽时不能推进。M6 的 H4 索引为 93→137→115 mm，M7 再到 159 mm，不能假设库存按单调前进取出。拆分时必须保留当前螺钉 ID、父对象、轨道坐标和库存依赖。32 颗安装计数不变。\n\n## C 工具准备\n\n普通 H3/H4/H5 选择及概念 H2.5 换装目前都在 RA3 宏内。M4/M5 和 M6 有延长杆/转接器变化，改变工具外形及 TCP；不能把标量工具模式更新视为已验证的机械换刀。RA3 停在 HOME 时提前选择模式，需要在新几何和其他机器人持件路径上重新验证，且不得提前执行工装分度、抬升或紧固。\n\n## D 等待姿态\n\nWaiting_Pose_Evidence.csv 列出 18 个含机器人运动宏的最后关节姿态及来源。完整顺序回放验证其他机器人在这些等待位时，单一活动机器人可以完成既定宏；这支持静止待机，不支持两个机器人同时进入危险区。现有 check_path() 一次检查一条活动轴轨迹，未进行两条轨迹的相对时序或完整组合采样。\n\n## E 资源占用\n\n不存在 WorkcellMotion 全局锁；5 个就绪步骤在 t=0 已并行。18 个放置/紧固/出料装载宏占用 Central_Assembly_Zone 与 Fixture 全时段，导致准备阶段也包含在中央资源租约中。将宏拆成中央区外准备和中央区内执行，可能改善流程模型；但它会改变动作空间和时间图，必须发布独立 v2、单独哈希、先建立 v2 规则下界，再比较同 v2 的 RL。v1→v2 收益不能归因于 DQN/PPO。\n\n## 下一步最小验证范围\n\n优先选择一条组件供料轴与另一机器人一个中央宏，冻结产品状态，验证所有候选同步相位及必要的持件几何；然后定义供料完成状态、轴位置、库存和 Reset 契约。再对一颗螺钉“脱离料槽后下一颗索引”验证局部联合轨迹。只有这些通过才增加独立准备动作。当前潜在安全可实现节省量 NA，而 v1 当前合法调度可改善量严格为 0 s。\n'''
    (study/'Parallel_Preparation_Review_CN.md').write_text(body,encoding='utf-8')
    publish(study,'Parallel_Preparation_Review_CN.md')
    print(json.dumps(totals,ensure_ascii=False),flush=True)


def load_study_model(checkpoint, algorithm, run_id):
    import io, yaml
    from src.training.checkpointing import hashes,load_checkpoint
    from src.agents.masked_dqn import MaskedDQN
    from src.agents.maskable_ppo import SessionMaskablePPO
    env=AssemblyEnv('assembly_demo_v1',root=ROOT)
    cfg=yaml.safe_load((ROOT/'config'/f'{algorithm}.yaml').read_text(encoding='utf-8'))
    payload=load_checkpoint(checkpoint,hashes(env,cfg))
    if algorithm=='dqn':
        agent=MaskedDQN(env.observation_space.shape[0],env.action_space.n,cfg)
        agent.load_state_dict(payload['agent']);env.close()
    else:agent=SessionMaskablePPO.load(io.BytesIO(payload['model_zip']),env=env,device='cpu')
    return agent,{'run_id':run_id,'checkpoint':str(checkpoint),'sha256':sha256(Path(checkpoint)),
                  'global_steps':payload['global_steps'],'hashes':payload['hashes']}


def evaluate_study(study, only=None, completed_only=False):
    import gc, torch
    from src.training.checkpointing import find_run
    from sb3_contrib.common.maskable.evaluation import evaluate_policy
    torch.set_num_threads(1)
    manifest=read(study/'study_manifest.json');baseline_time=manifest['baseline_makespan_s']
    prep=read(study/'preparation_metrics.json')
    rows=[];candidates=[];selected={};details={}
    if (study/'selected_policies.json').exists():selected=read(study/'selected_policies.json')
    def run_case(agent, algorithm, seed=None, run_id=None, label=None, source=None):
        case=[];official=None
        if algorithm=='maskable_ppo':
            official_env=AssemblyEnv('assembly_demo_v1',root=ROOT)
            rewards,lengths=evaluate_policy(agent,official_env,n_eval_episodes=3,deterministic=True,
                                             return_episode_rewards=True,warn=False,use_masking=True)
            official={'api':'sb3_contrib.common.maskable.evaluation.evaluate_policy',
                      'use_masking':True,'rewards':[float(x) for x in rewards],'lengths':[int(x) for x in lengths]}
            official_env.close()
        for repeat,evaluation_seed in enumerate([202,203,204],1):
            env=AssemblyEnv('assembly_demo_v1',root=ROOT)
            result=rollout(env,agent,evaluation_seed)
            assert all(result[k]==manifest['hashes']['masked_dqn'][k] for k in ['schema_hash','task_graph_hash','duration_model_hash','config_hash'])
            central=sum(e['end_process_s']-e['start_process_s'] for e in env.action_events if 'Central_Assembly_Zone' in e['resources'])
            success=result['success'];value=result['modeled_makespan_s']
            row={'algorithm':algorithm,'scenario':'assembly_demo_v1','run_id':run_id,'seed':seed,'checkpoint_label':label,
                 'evaluation_repeat':repeat,'evaluation_seed':evaluation_seed,'success':success,'policy_makespan_s':value,
                 'baseline_makespan_s':baseline_time,'improvement_pct':100*(baseline_time-value)/baseline_time if success else None,
                 'placements':len(env.state.completed_placements),'screws':len(env.state.completed_screws),
                 'clamps':len(env.state.completed_internal_clamps),'inventory':env.state.inventory,
                 'invalid_actions':result['invalid_actions'],'safety_rejections':result['safety_rejections'],
                 'RA1_active_s':result['robot_active_s']['RA1'],'RA1_wait_s':result['robot_wait_s']['RA1'],
                 'RA2_active_s':result['robot_active_s']['RA2'],'RA2_wait_s':result['robot_wait_s']['RA2'],
                 'RA3_active_s':result['robot_active_s']['RA3'],'RA3_wait_s':result['robot_wait_s']['RA3'],
                 'shared_zone_occupied_s':central,'serialized_infeed_wait_s':prep['serialized_infeed_wait_s'],
                 'initial_readiness_wait_s':.5,'measured_feeder_queue_wait_s':None,
                 'conveyor_active_s':result['conveyor_active_s'],'energy':None,
                 'supply_order':result['action_trace'][:5],'action_trace':result['action_trace'],
                 'evidence_level':'ASSEMBLY_DEMO / MODEL_ESTIMATED','physical_production_time_s':None,
                 'checkpoint_path':source.get('checkpoint') if source else None,
                 'checkpoint_sha256':source.get('sha256') if source else None,
                 'deterministic_repeat_not_generalization':True,
                 'official_maskable_reward':official['rewards'][repeat-1] if official else None}
            rows.append(row);case.append(row)
            if official:assert abs(official['rewards'][repeat-1]-result['return_'])<1e-4
            env.close()
        return case,official
    for rule in ['baseline_fixed','baseline_ready_priority']:
        case,_=run_case(rule,rule)
    for algo in ([only] if only else ['dqn','ppo']):
        algorithm='masked_dqn' if algo=='dqn' else 'maskable_ppo';choices=[]
        for seed in [7,17,27]:
            jobfile=study/f'train_{algo}_{seed}.json'
            if completed_only and (not jobfile.exists() or read(jobfile).get('status')!='completed'):continue
            job=read(jobfile);assert job['status']=='completed'
            directory=find_run(ROOT,job['run_id'])
            if algo=='ppo':
                callback=directory/'sessions'/job['session_id']/'maskable_eval/evaluations.npz'
                assert callback.exists(),'Official MaskableEvalCallback evidence missing'
                with np.load(callback) as data:
                    callback_info={k:data[k].tolist() for k in data.files}
                save(study/f'MaskableEvalCallback_seed_{seed}.json',{'source':str(callback),**callback_info})
            for label in ['best','latest']:
                frozen=Path(job['checkpoint_path']) if label=='latest' else study/'selected_checkpoint_snapshots'/f'{algo}_{seed}_best.pt'
                if label=='best' and not frozen.exists():
                    frozen.parent.mkdir(exist_ok=True);shutil.copy2(directory/'checkpoints/best.pt',frozen)
                agent,source=load_study_model(frozen,algo,job['run_id'])
                case,official=run_case(agent,algorithm,seed,job['run_id'],label,source)
                success_rate=sum(r['success'] for r in case)/len(case)
                # No fastest-success selection: a candidate must finish every evaluation.
                mean=float(np.mean([r['policy_makespan_s'] for r in case])) if success_rate==1 else None
                optimizer=agent.optimizer if algo=='dqn' else agent.policy.optimizer
                adam_steps=max((int(v['step'].item()) if hasattr(v.get('step'),'item') else int(v.get('step',0)) for v in optimizer.state.values()),default=0)
                row={'algorithm':algorithm,'scenario':'assembly_demo_v1','run_id':job['run_id'],'seed':seed,
                     'checkpoint_label':label,'checkpoint_path':source['checkpoint'],'checkpoint_sha256':source['sha256'],
                     'checkpoint_steps':source['global_steps'],'success_rate':success_rate,'mean_policy_makespan_s':mean,
                     'improvement_pct':100*(baseline_time-mean)/baseline_time if mean else None,
                     'evaluations':len(case),'actual_optimizer_steps':adam_steps,
                     'training_wall_s':job['training_wall_s'],'all_no_invalid':all(not r['invalid_actions'] and not r['safety_rejections'] for r in case),
                     'supply_order':case[0]['supply_order'],'total_timesteps':job['total_timesteps']}
                assert sha256(frozen)==source['sha256']
                row['immutable_checkpoint_path']=str(frozen)
                candidates.append(row);choices.append(row)
                details[f'{algo}_{seed}_{label}']={'checkpoint_source':source,'official_maskable_evaluation':official,'evaluations':case}
                if algo=='ppo':agent.get_env().close()
                del agent;gc.collect()
        eligible=[r for r in choices if r['success_rate']==1 and r['all_no_invalid']]
        if not eligible:raise RuntimeError(f'No complete safe {algo} policy')
        # Ties prefer a current-session final checkpoint, then the predeclared seed order.
        chosen=min(eligible,key=lambda r:(r['mean_policy_makespan_s'],r['checkpoint_label']!='latest',[7,17,27].index(r['seed'])))
        selected[algo]=chosen
    suffix=('_'+only if only else '')+('_available' if completed_only else '')
    csv_write(study/f'Evaluations_DQN_vs_PPO{suffix}.csv',rows)
    csv_write(study/f'Checkpoint_Comparison{suffix}.csv',candidates)
    save(study/f'evaluation_details{suffix}.json',details);save(study/'selected_policies.json',selected)
    if not only and not completed_only:
        progress=[]
        for algo in ['dqn','ppo']:
            for seed in [7,17,27]:
                job=read(study/f'train_{algo}_{seed}.json')
                with (Path(job['result_folder'])/'Training_Progress.csv').open(encoding='utf-8-sig',newline='') as handle:
                    progress.extend(csv.DictReader(handle))
        csv_write(study/'Training_Progress.csv',progress)
        publish(study,'Evaluations_DQN_vs_PPO.csv');publish(study,'Training_Progress.csv')
    print('SELECTED_POLICIES '+json.dumps(selected,ensure_ascii=False),flush=True)


def animate(study, algorithm):
    import io, torch, yaml
    from src.agents.masked_dqn import MaskedDQN
    from src.agents.maskable_ppo import SessionMaskablePPO
    from src.training.checkpointing import load_checkpoint,hashes
    from src.demo.playback import play
    torch.set_num_threads(1)
    env=AssemblyEnv('assembly_demo_v1',root=ROOT)
    if algorithm=='rule':
        agent='baseline_fixed';source={'rule':agent};prefix='Rule_Based';train_seconds=0
    else:
        selection=read(study/'selected_policies.json')[algorithm]
        checkpoint=Path(selection['immutable_checkpoint_path'])
        cfg=yaml.safe_load((ROOT/'config'/f'{algorithm}.yaml').read_text(encoding='utf-8'))
        assert sha256(checkpoint)==selection['checkpoint_sha256']
        payload=load_checkpoint(checkpoint,hashes(env,cfg))
        if algorithm=='dqn':
            agent=MaskedDQN(env.observation_space.shape[0],env.action_space.n,cfg)
            agent.load_state_dict(payload['agent'])
        else:agent=SessionMaskablePPO.load(io.BytesIO(payload['model_zip']),env=env,device='cpu')
        source={'run_id':selection['run_id'],'checkpoint':str(checkpoint),'sha256':selection['checkpoint_sha256'],
                'global_steps':payload['global_steps'],'hashes':payload['hashes']}
        prefix='DQN' if algorithm=='dqn' else 'PPO'
        train_seconds=selection['training_wall_s']
    result=rollout(env,agent,202)
    assert result['success'] and result['screws_completed']==32
    result['policy_source']=source
    csv_write(study/f'{prefix}_Model_Action_Timeline.csv',env.action_events)
    save(study/f'{prefix}_policy_source.json',source)
    output=play(ROOT,env.action_events,result,rate=10,policy_label='study_'+algorithm)
    folder=Path(output['result_folder'])
    actual=read(folder/'animation_result.json')
    record={'algorithm':algorithm,'result_folder':str(folder),'training_wall_time_s':train_seconds,**actual}
    record['training_wall_time_s']=train_seconds
    save(study/f'{prefix}_animation.json',record)
    shutil.copy2(folder/'animation_timeline.csv',study/f'{prefix}_Animation_Timeline.csv')
    env.close();print('RESEARCH_ANIMATION_RESULT '+json.dumps(record,ensure_ascii=False),flush=True)


def finalize(study):
    import statistics, difflib, platform
    from importlib.metadata import version
    manifest=read(study/'study_manifest.json');selection=read(study/'selected_policies.json')
    baseline=read(study/'baseline_metrics.json');analysis=read(study/'scheduling_analysis.json')
    jobs=[read(study/f'train_{algo}_{seed}.json') for algo in ['dqn','ppo'] for seed in [7,17,27]]
    assert all(j['status']=='completed' and j['stop_reason']=='wall_budget' for j in jobs)
    assert analysis['CURRENT_SCHEDULING_HEADROOM']==0
    with (study/'Checkpoint_Comparison.csv').open(encoding='utf-8-sig',newline='') as handle:candidates=list(csv.DictReader(handle))
    assert all(float(c['success_rate'])==1 and abs(float(c['mean_policy_makespan_s'])-manifest['baseline_makespan_s'])<1e-8 for c in candidates)
    replays={k:read(study/f'{p}_animation.json') for k,p in [('rule','Rule_Based'),('dqn','DQN'),('ppo','PPO')]}
    for r in replays.values():
        assert r['status']=='ANIMATION_READY' and r['reset_passed']
        assert (r['placements_completed'],r['screws_completed'],r['clamps_completed'],r['inventory_remaining'])==(9,32,4,0)
        assert not r['preloaded_assembled_prefix'] and r['PHYSICAL_VALIDATION_STATUS']=='NOT_VALIDATED'
        restored=read(Path(r['result_folder'])/'reset_inventory.json');assert restored['restored_external_stock']==32
    for algo in ['dqn','ppo']:
        assert replays[algo]['policy_source']['sha256']==selection[algo]['checkpoint_sha256']
    rows=[]
    for rule in ['baseline_fixed','baseline_ready_priority','exhaustive_search']:
        rows.append({'algorithm':rule,'scenario':'assembly_demo_v1','run_id':None,'seed':None,
            'training_wall_s':0,'computer_training_budget_s':0,'total_timesteps':0,'steps_added':0,'episodes':None,
            'success_rate':1,'baseline_makespan_s':manifest['baseline_makespan_s'],
            'policy_makespan_s':manifest['baseline_makespan_s'],'improvement_pct':0,
            'evidence_level':'ASSEMBLY_DEMO / MODEL_ESTIMATED','checkpoint_path':None,
            'animation_result':replays['rule']['status'] if rule=='baseline_fixed' else 'MODEL_ONLY_NOT_SEPARATELY_REPLAYED'})
    totals={}
    for algo,algorithm in [('dqn','masked_dqn'),('ppo','maskable_ppo')]:
        group=[j for j in jobs if j['algorithm']==algorithm]
        totals[algo]={k:sum(j[k] for j in group) for k in ['budget_s','training_wall_s','session_wall_s','process_wall_s','steps_added','episodes_added','eval_wall_s','checkpoint_wall_s']}
        for j in group:
            candidate=next(c for c in candidates if c['run_id']==j['run_id'] and c['checkpoint_label']=='latest')
            animated=j['run_id']==selection[algo]['run_id']
            rows.append({'algorithm':algorithm,'scenario':'assembly_demo_v1','run_id':j['run_id'],'seed':j['seed'],
                'training_wall_s':j['training_wall_s'],'computer_training_budget_s':j['budget_s'],
                'session_wall_s':j['session_wall_s'],'process_wall_s':j['process_wall_s'],
                'total_timesteps':j['total_timesteps'],'steps_added':j['steps_added'],'episodes':j['episodes'],
                'episodes_added':j['episodes_added'],'success_rate':float(candidate['success_rate']),
                'baseline_makespan_s':manifest['baseline_makespan_s'],'policy_makespan_s':float(candidate['mean_policy_makespan_s']),
                'improvement_pct':float(candidate['improvement_pct']),'evidence_level':'ASSEMBLY_DEMO / MODEL_ESTIMATED',
                'checkpoint_path':j['checkpoint_path'],'checkpoint_sha256':sha256(Path(j['checkpoint_path'])),
                'actual_optimizer_steps':int(candidate['actual_optimizer_steps']),
                'animation_result':replays[algo]['status'] if animated else 'NOT_REPLAYED_SELECTED_SEED_ONLY',
                'animation_result_folder':replays[algo]['result_folder'] if animated else None,
                'animation_wall_time_s':replays[algo]['animation_wall_time_s'] if animated else None,
                'resumed_existing_full_product':j['resumed']})
    csv_write(study/'本轮算法对比.csv',rows);csv_write(study/'Training_Sessions.csv',jobs)
    returns=[]
    for j in jobs:
        with (Path(j['result_folder'])/'episodes.csv').open(encoding='utf-8-sig',newline='') as handle:episodes=list(csv.DictReader(handle))
        rewards=[float(x['return']) for x in episodes]
        returns.append({'algorithm':j['algorithm'],'seed':j['seed'],'episodes':len(episodes),
            'training_success_rate':sum(e['success'].lower()=='true' for e in episodes)/len(episodes),
            'min_return':min(rewards),'max_return':max(rewards),'std_return':statistics.pstdev(rewards)})
    csv_write(study/'Episode_Return_Audit.csv',returns)
    animation_rows=[]
    for algo,r in replays.items():
        animation_rows.append({'algorithm':algo,'model_makespan_s':r['modeled_assembly_time_s'],
            'animation_wall_time_s':r['animation_wall_time_s'],'training_wall_time_s':r['training_wall_time_s'],
            'status':r['status'],'placements':r['placements_completed'],'screws':r['screws_completed'],
            'clamps':r['clamps_completed'],'final_stock':r['inventory_remaining'],'reset_stock':32,
            'reset_passed':r['reset_passed'],'result_folder':r['result_folder']})
    csv_write(study/'Animation_Acceptance.csv',animation_rows)
    protected=[{'path':p,'expected_sha256':h,'actual_sha256':sha256(Path(p)),'unchanged':sha256(Path(p))==h}
               for p,h in manifest['protected_inputs'].items()]
    assert all(x['unchanged'] for x in protected)
    csv_write(study/'Protected_Inputs_After.csv',protected)
    # Preserve original progress counters, and separately expose true Adam step counts.
    with (study/'Training_Progress.csv').open(encoding='utf-8-sig',newline='') as handle:progress=list(csv.DictReader(handle))
    for row in progress:
        raw=int(row['updates']);row['raw_update_counter']=raw
        row['raw_counter_unit']='SB3 optimization epochs' if row['algorithm']=='maskable_ppo' else 'Adam steps'
        row['optimizer_steps']=raw*4 if row['algorithm']=='maskable_ppo' else raw
        row['optimizer_step_basis']='n_steps=256, batch_size=64, target_kl=None; verified against saved Adam state' if row['algorithm']=='maskable_ppo' else 'DQN optimizer.step counter'
    for j in jobs:
        last=next(r for r in reversed(progress) if r['run_id']==j['run_id'])
        actual=next(r['actual_optimizer_steps'] for r in rows if r['run_id']==j['run_id'])
        assert last['optimizer_steps']==actual
    csv_write(study/'Training_Progress.csv',progress)
    report=f'''# 本轮整件装配训练与调度研究\n\n结论：首轮正式训练及三套完整离线回放完成；当前场景的调度周期改善率为 0%。CURRENT_SCHEDULING_HEADROOM = 0。按情况 C 停止延长训练，未追加 20 分钟，也未修改 v1 基准。\n\n## 训练执行\n\n场景 assembly_demo_v1，随机种子 7、17、27，每种算法 3 × 5 分钟电脑墙钟预算。种子 7 在五类版本哈希完全一致后续训既有整件模型，17/27 独立新建；未使用 software_test 模型。旧 checkpoint、历史会话和严格场景保留。\n\n|算法|墙钟预算|会话实耗（含评估/保存）|其中训练活动时间|本轮新增步数|本轮完整回合|\n|---|---:|---:|---:|---:|---:|\n'''
    for algo in ['dqn','ppo']:
        t=totals[algo]
        report+=f"|{algo.upper()}|{t['budget_s']/60:.2f} 分钟|{t['session_wall_s']/60:.3f} 分钟|{t['training_wall_s']/60:.3f} 分钟|{t['steps_added']:,}|{t['episodes_added']:,}|\n"
    report+='''\n5 分钟约束使用电脑墙钟，含会话内验证和周期保存；最终验证/保存及 PPO 完整 rollout 更新边界可能产生小量超时。训练活动时间扣除评估和保存，因此少于预算，不能把这部分差额解释为少跑了预算。详见 Training_Sessions.csv。每个会话独立目录，30 秒周期 checkpoint，最终版本在 sessions/<session_id>/checkpoint.pt 固定保存；种子 7 的原始 latest/best 另有本轮备份。\n\n实时数据见各会话 Training_Progress.csv 与 training_console.log。原 PPO `updates`/`gradient_updates` 口径是 SB3 优化 epoch；本轮汇总新增 optimizer_steps，按 256/64=4 个 minibatch/epoch 转换并与保存的 Adam step 状态逐项核对。它与 DQN 单次 optimizer.step 才是同一计数单位。该转换没有修改算法或训练权重。\n\n## 公平评估\n\n每个种子的 best 和 latest 均按相同模型独立评估，三个确定性重复仅检验复现性，不是泛化证据。PPO 训练使用 MaskableEvalCallback，最终另调用 sb3-contrib mask-aware evaluate_policy，启用 use_masking=True，并核对奖励与动作长度。训练回合最小时间未用于挑选成绩。\n\n所有训练种子 best/latest 均完成规定产品，确定性评估完成率 100%，模型周期 1657.3230970751513 s，改善率 0%。候选按完整成功率、无非法执行、平均整件周期排序；并列时固定优先本轮 latest，再按预先确定的种子顺序选 7。没有挑最快成功样本隐藏失败。\n\n|策略|完成率|整件模型周期|相对固定规则|\n|---|---:|---:|---:|\n|固定规则|100%|1657.323097 s|0%|\n|就绪优先规则|100%|1657.323097 s|0%|\n|穷举下界|100%|1657.323097 s|0%|\n|DQN（三种子）|100%|1657.323097 s|0%|\n|MaskablePPO（三种子）|100%|1657.323097 s|0%|\n\n种子/检查点的供料顺序差异见 Checkpoint_Comparison.csv，完整评估见 Evaluations_DQN_vs_PPO.csv。相同确定性模型里没有任务周期随机扰动，不宣称统计泛化或实机收敛。能耗 NA。\n\n## 为什么没有周期改善\n\n全部 120 条合法序列已穷举，固定/就绪规则及 100 次随机调度均达到动作依赖 DAG 的理论下界。44 个决策里仅 4 个多选，它们仅改变 5 个 t=0 供料就绪动作的派发顺序。有效周期调度自由度为 0。掩码禁止有工作可派发时等待。\n\n当前 reward 与完成周期对应，所有合法策略的整回合回报相同；gamma=1。DQN epsilon 衰减、PPO rollout 或增大网络都无法创造不存在的周期差异，因此不作无依据的超参数实验。观察包含资源、工具、库存、前置状态；没有发现有效合法动作被错误屏蔽的证据。\n\n不存在 WorkcellMotion 全局锁。宏内部组件送料 28.21875 s、螺钉送料 21.572352 s、普通工具选择 22.8 s、概念换装 15 s；这些时间已包含在总周期内，不能直接删减。准备并行需要新的联合轨迹、轴/库存/工具状态和 Reset 证据，当前未创建 v2。流程建模收益与同场景 RL 收益必须分开。详见 Parallel_Preparation_Review_CN.md。\n\n## 资源指标\n\n'''
    for robot in ['RA1','RA2','RA3']:
        report+=f"- {robot} 宏占用 {baseline['robot_active_s'][robot]:.6f} s，未占用 {baseline['robot_wait_s'][robot]:.6f} s。\n"
    report+='''\n这里的活动时间是资源被整个宏预留的时间，包含工具和送料，不是实测关节持续运动时间。共享区占用见 Resource_Occupancy.csv，独立送料轴时长见评估 CSV。宏内顺序送料等待合计 49.791102 s，加起始就绪 0.5 s；送料轴缺料排队等待未测量，记 NA，不与轴 inactive 混用。\n\n## RoboDK 完整动画\n\n'''
    for row in animation_rows:
        report+=f"- {row['algorithm']}：{row['status']}，9 放置、32 外装螺钉、4 简化夹紧、成品出料，库存 32→0→Reset 32；动画墙钟 {row['animation_wall_time_s']:.3f} s。记录：`{row['result_folder']}`。\n"
    report+='''\n每个学习算法仅回放被选中的一个种子策略；其余种子完成模型级评估，未声称全部种子分别动画验收。model_makespan_s、animation_wall_time_s、training_wall_time_s 分列，动画墙钟包含连接、渲染、记录和 Reset，不能用作生产周期。关键截图来自真实离线回放，未生成或宣称存在录像。\n\n9/32/4、释放后的 CAD 位姿、出料、库存和 Reset 均按现有简化场景检查。仍保留此前 SIMULATION_ONLY 工具/工装、采样碰撞和第四 H2.5 夹具尖端演示限制；物理性能 NOT_VALIDATED。原工作站与严格装配门禁未修改。\n\n## 下次使用\n\n双击 RL\\训练装配DQN.cmd 或 RL\\训练装配PPO.cmd，选 **2 继续本场景旧实验**，再选择本轮 run_id，输入分钟数。选 1 则创建独立实验。Ctrl+C 请求保存并结束本次会话；PPO 在完整 rollout 更新边界保存。当前 v1 已无周期优化余量，不建议为了获得正改善率继续盲目延长训练。\n\n可复现的研究与回放命令见 reproduction_commands.txt。下一项有价值的工作是对一个独立送料步骤建立联合碰撞与状态契约，再以独立 v2 验证新的规则下界；本轮停止在此，不自动改建场景。\n'''
    report+='\n## 不同训练种子的最终策略\n\n下列动作均在模型 t=0 派发；15=A 组件供料、16=B 组件供料、17=H3、18=H4、19=H5。后续装配链完全相同。\n\n|算法|种子|最终供料派发顺序|实际 Adam step 累计|\n|---|---:|---|---:|\n'
    for candidate in candidates:
        if candidate['checkpoint_label']=='latest':
            report+=f"|{candidate['algorithm']}|{candidate['seed']}|{candidate['supply_order']}|{candidate['actual_optimizer_steps']}|\n"
    (study/'Algorithm_Comparison_CN.md').write_text(report,encoding='utf-8')
    (study/'本轮研究结论_CN.md').write_text(report,encoding='utf-8')
    save(study/'research_summary.json',{'status':'COMPLETED','totals':totals,'selected':selection,'animations':animation_rows,
        'CURRENT_SCHEDULING_HEADROOM':0,'improvement_pct':0,'physical_validation':'NOT_VALIDATED','results_folder':str(study)})
    for name in ['Algorithm_Comparison_CN.md','Training_Progress.csv']:publish(study,name)
    for name in ['本轮算法对比.csv','本轮研究结论_CN.md']:
        target=study.parent/name
        if target.exists():
            backup=study/'previous_reports'/name;backup.parent.mkdir(exist_ok=True)
            if not backup.exists():shutil.copy2(target,backup)
        shutil.copy2(study/name,target)
    commands=['# PowerShell',f"Set-Location -LiteralPath '{ROOT}'",f"& '.\\.venv\\Scripts\\python.exe' scripts\\assembly_scheduling_study.py evaluate --study '{study}'"]
    for algo in ['rule','dqn','ppo']:commands.append(f"& '.\\.venv\\Scripts\\python.exe' scripts\\assembly_scheduling_study.py animate --algorithm {algo} --study '{study}'")
    commands.extend(['','Existing experiment resume (creates an independent result session):'])
    for algo in ['dqn','ppo']:commands.append(f"& '.\\.venv\\Scripts\\python.exe' main.py resume --run-id {selection[algo]['run_id']} --minutes 5")
    (study/'reproduction_commands.txt').write_text('\n'.join(commands)+'\n',encoding='utf-8')
    evidence=[]
    for algo,r in replays.items():
        source=Path(r['result_folder']);dst=study/'evidence'/algo;dst.mkdir(parents=True,exist_ok=True)
        for name in ['00_initial.png','first_screw_before.png','first_screw_middle.png','first_screw_after.png','99_finished_product.png']:
            image=source/'evidence'/name
            if image.exists():shutil.copy2(image,dst/name);evidence.append(f'- {algo}：{dst/name}')
        for name in ['final_product_pose_checks.csv','reset_inventory.json','reset_result.json','runtime_state.json']:
            if (source/name).exists():shutil.copy2(source/name,dst/name)
    (study/'截图索引.md').write_text('# 本轮实际离线回放截图\n\n'+'\n'.join(evidence),encoding='utf-8')
    changed={'src/training/train.py':'训练进度 CSV、基准/改善率/最近奖励与成功率；后续启动时从 Adam 状态显示真实 optimizer step。未更改学习或保存逻辑。',
             'src/training/callbacks.py':'记录最近 100 回合回报供终端显示。',
             'src/reporting/terminal_dashboard.py':'补充用户要求的实时指标，保留未知值 NA。',
             'src/reporting/session_results.py':'装配启动器续训提示由通用主菜单编号改为实际选项 2。',
             'scripts/assembly_scheduling_study.py':'复用现有模型/训练器进行穷举、六会话编排、掩码评估、冻结检查点回放和报告。'}
    modified=[];diffs=[];source_snapshot=study/'source_after'
    for rel,reason in changed.items():
        source=ROOT/rel;old=study/'source_before'/rel;dst=source_snapshot/rel;dst.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(source,dst)
        modified.append({'path':str(source),'before_sha256':sha256(old) if old.exists() else None,'after_sha256':sha256(source),'reason':reason})
        if old.exists():diffs.extend(difflib.unified_diff(old.read_text(encoding='utf-8').splitlines(True),source.read_text(encoding='utf-8').splitlines(True),fromfile='before/'+rel,tofile='after/'+rel))
    csv_write(study/'Modified_Source_Hashes.csv',modified)
    (study/'source_changes.patch').write_text(''.join(diffs),encoding='utf-8')
    (study/'modified_files.md').write_text('# 本轮修改文件\n\n'+'\n'.join(f"- `{r['path']}`：{r['reason']}" for r in modified)+
        '\n\n新增本轮研究目录、reports 分析报告和训练结果根目录两份本轮汇总。六个训练会话分别保存。未修改场景配置、任务图、资源锁、运动缓存、原工作站或严格工艺门禁。\n\n原始进程的 PPO 更新计数沿用 SB3 epoch，汇总明确换算并核对真实 Adam step；后续启动终端已直接读取 Adam 状态。研究脚本的第一次 PPO JSON 导出遇到 NumPy int32 序列化错误，已转换为原生标量并重跑通过，失败与重试日志均保留。\n',encoding='utf-8')
    save(study/'runtime_versions.json',{'python':platform.python_version(),'platform':platform.platform(),
        'packages':{k:version(k) for k in ['numpy','torch','gymnasium','stable-baselines3','sb3-contrib','robodk']},
        'device':'cpu','torch_threads_per_training_process':1,'RoboDK_port':20507,'real_robot_connection':False})
    print(json.dumps({'status':'COMPLETED','totals':totals,'results_folder':str(study)},ensure_ascii=False),flush=True)


def figures(study):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.font_manager import FontProperties
    font=FontProperties(fname='msyh.ttc')
    baseline=read(study/'baseline_metrics.json');summary=read(study/'research_summary.json')
    fig,axes=plt.subplots(1,2,figsize=(12,4.6),layout='constrained')
    vals=[baseline['modeled_makespan_s'],summary['selected']['dqn']['mean_policy_makespan_s'],summary['selected']['ppo']['mean_policy_makespan_s']]
    labels=['规则基准','DQN 最佳','PPO 最佳'];colors=['#64748b','#0d9488','#2563eb']
    bars=axes[0].barh(range(3),vals,color=colors,height=.55)
    axes[0].set_yticks(range(3),labels,fontproperties=font);axes[0].invert_yaxis();axes[0].set_xlim(0,1900)
    for bar,value in zip(bars,vals):axes[0].text(value+20,bar.get_y()+bar.get_height()/2,f'{value:.2f} s',va='center',fontsize=10)
    axes[0].set_xlabel('模型整件周期（秒）',fontproperties=font)
    axes[0].set_title('全部达到同一模型下界，改善率 0%',fontproperties=font)
    robots=['RA1','RA2','RA3'];busy=[baseline['robot_active_s'][r] for r in robots];idle=[baseline['robot_wait_s'][r] for r in robots]
    axes[1].barh(robots,busy,color='#2563eb',label='宏占用')
    axes[1].barh(robots,idle,left=busy,color='#dbe4ee',label='未占用')
    for i,(b,w) in enumerate(zip(busy,idle)):
        axes[1].text(b/2,i,f'{b:.1f}',ha='center',va='center',color='white')
        axes[1].text(b+w/2,i,f'{w:.1f}',ha='center',va='center')
    axes[1].set_xlabel('模型资源时间（秒）',fontproperties=font);axes[1].set_title('资源占用不能直接等同可并行空间',fontproperties=font)
    axes[1].legend(prop=font,loc='lower right');axes[1].invert_yaxis()
    for ax in axes:
        ax.spines[['top','right']].set_visible(False);ax.grid(axis='x',alpha=.15);ax.set_axisbelow(True)
    fig.suptitle('assembly_demo_v1 · 3 个训练种子/算法 · 物理性能未验证',fontproperties=font,fontsize=14)
    fig.savefig(study/'模型周期与资源占用.png',dpi=160);plt.close(fig)


def main():
    p=argparse.ArgumentParser();p.add_argument('phase',choices=['analyze','train','animate','review','evaluate','finalize','figures']);p.add_argument('--study')
    p.add_argument('--algorithm',choices=['rule','dqn','ppo'],default='rule')
    p.add_argument('--only',choices=['dqn','ppo'])
    p.add_argument('--completed-only',action='store_true')
    args=p.parse_args();study=current_study(args.study)
    if args.phase=='animate':animate(study,args.algorithm)
    elif args.phase=='evaluate':evaluate_study(study,args.only,args.completed_only)
    else:{'analyze':analyze,'train':train_queue,'review':review_preparation,'finalize':finalize,'figures':figures}[args.phase](study)

if __name__=='__main__':main()
