"""Integrated main.py commands for the independently labelled demo scene."""
from pathlib import Path
import io,json,os
from src.envs.assembly_env import AssemblyEnv
from src.training.evaluate import rollout
from src.training.checkpointing import find_run,load_checkpoint,hashes
from src.agents.masked_dqn import MaskedDQN
from src.agents.maskable_ppo import SessionMaskablePPO

def runs(root,algo=None):
    import yaml
    result=[]
    env=AssemblyEnv('assembly_demo_v1',root=root)
    compatible={k:hashes(env,yaml.safe_load((Path(root)/'config'/filename).read_text(encoding='utf-8'))) for k,filename in [('masked_dqn','dqn.yaml'),('maskable_ppo','ppo.yaml')]}
    env.close()
    for p in (Path(root)/'runs').glob('**/run.json'):
        m=json.loads(p.read_text(encoding='utf-8'))
        if m.get('scenario')=='assembly_demo_v1' and (algo is None or m.get('algorithm')=={'dqn':'masked_dqn','ppo':'maskable_ppo'}.get(algo,algo)):
            if m.get('model_hashes')==compatible.get(m['algorithm']) and (p.parent/'checkpoints/latest.pt').exists():result.append((p.stat().st_mtime,p.parent,m))
    return sorted(result,reverse=True,key=lambda x:x[0])

def policy(root,run_id,checkpoint='latest'):
    import yaml
    directory=find_run(root,run_id);meta=json.loads((directory/'run.json').read_text(encoding='utf-8'))
    if meta['scenario']!='assembly_demo_v1':raise ValueError('仅允许当前装配演示场景模型，旧示例和严格场景模型不兼容。')
    env=AssemblyEnv('assembly_demo_v1',root=root)
    cfg=yaml.safe_load((Path(root)/'config'/('dqn.yaml' if meta['algorithm']=='masked_dqn' else 'ppo.yaml')).read_text(encoding='utf-8'))
    payload=load_checkpoint(directory/'checkpoints'/f'{checkpoint}.pt',hashes(env,cfg))
    if meta['algorithm']=='masked_dqn':
        model=MaskedDQN(env.observation_space.shape[0],env.action_space.n,cfg);model.load_state_dict(payload['agent'])
    else:model=SessionMaskablePPO.load(io.BytesIO(payload['model_zip']),env=env,device='cpu')
    from .common import sha256
    checkpoint_path=directory/'checkpoints'/f'{checkpoint}.pt'
    model.demo_checkpoint_info={'run_id':run_id,'checkpoint':str(checkpoint_path),'sha256':sha256(checkpoint_path),'global_steps':payload['global_steps'],'hashes':payload['hashes']}
    return model

def compare(root):
    from .common import result_folder,csv_write,save,DEMO
    import shutil
    folder=result_folder('策略对比');rows=[];all_results={};timelines=[];sources={}
    choices=[('顺序规则','baseline_fixed'),('就绪优先规则','baseline_ready_priority')]
    for algo in ['dqn','ppo']:
        candidates=runs(root,algo)
        if candidates:
            try:choices.append((algo.upper(),policy(root,candidates[0][2]['run_id'])))
            except ValueError as ex:print('旧版本演示模型不可直接续用：',ex,flush=True)
    baseline=None
    for name,model in choices:
        env=AssemblyEnv('assembly_demo_v1',root=root);result=rollout(env,model)
        sources[name]=getattr(model,'demo_checkpoint_info',{'rule':model})
        value=result.get('modeled_makespan_s')
        if baseline is None:baseline=value
        rows.append({'policy':name,'success':result['success'],'modeled_assembly_time_s':value,'baseline_s':baseline,
            'improvement_pct':100*(baseline-value)/baseline if value and baseline else None,
            'screws':result['screws_completed'],'clamps':len(env.state.completed_internal_clamps),
            'meaningful_choice_ratio':result['meaningful_choice_ratio'],'evidence':'ASSEMBLY_DEMO / MODEL_ESTIMATED','real_production_s':None})
        all_results[name]=result
        for e in env.action_events:timelines.append({'policy':name,**e})
        save(folder/(name+'_policy_trace.json'),result['action_trace']);env.close()
    csv_write(folder/'comparisons.csv',rows);csv_write(folder/'action_timeline.csv',timelines)
    save(folder/'comparison_details.json',all_results)
    save(folder/'policy_sources.json',sources)
    shutil.copy2(Path(root)/'config/assembly_demo_v1.yaml',folder/'配置快照.yaml')
    shutil.copy2(DEMO/'data/duration_model.csv',folder/'duration_model.csv')
    (folder/'本次总结.txt').write_text('同一产品任务、速度、资源及时间模型的公平对比。\n未测量实机时间。\n'+json.dumps(rows,ensure_ascii=False,indent=2),encoding='utf-8')
    save(DEMO/'latest_comparison.json',{'folder':str(folder)})
    for row in rows:print(row,flush=True)
    return {'status':'MODEL_COMPLETED','result_folder':str(folder),'comparisons':rows}

def dispatch(root,args):
    root=Path(root)
    if args.demo_action=='prepare':
        from .planner import compile_demo
        from .scenario import build
        from .timing import retime_cache
        compile_demo('M8');retime_cache();build(root);return {'status':'PRECOMPUTED'}
    if args.demo_action=='train':
        from src.training.train import train,resume
        run_id=args.run_id
        if args.minutes is None:
            previous=runs(root,args.algo)
            print('当前场景 assembly_demo_v1 | 模型训练 | 证据 ASSEMBLY_DEMO / MODEL_ESTIMATED')
            choice=input('1 新建实验  2 继续本场景旧实验  0 退出 > ').strip()
            if choice=='0':return None
            if choice=='2':
                if not previous:raise ValueError('还没有本场景的可续训模型。')
                for i,(_,_,meta) in enumerate(previous[:10],1):print(i,meta['run_id'],meta.get('global_steps'))
                run_id=previous[int(input('选择实验编号 > '))-1][2]['run_id']
            elif choice!='1':raise ValueError('无效选择')
            minutes=float(input('本次训练分钟数（例如 1） > ').strip() or '1')
        else:minutes=args.minutes
        if run_id:
            candidates=[m for _,_,m in runs(root,args.algo) if m['run_id']==run_id]
            if not candidates:raise ValueError('选定实验不属于本场景及算法')
            return resume(root,run_id,minutes=minutes,max_steps=args.max_steps)
        return train(root,args.algo,'assembly_demo_v1',minutes=minutes,max_steps=args.max_steps)
    if args.demo_action=='compare':
        result=compare(root)
        if args.interactive:
            choice=input('播放策略？1 顺序规则 2 就绪规则 3 DQN 4 PPO 0 结束 > ').strip()
            if choice in ['1','2','3','4']:
                import copy
                following=copy.copy(args);following.demo_action='play';following.interactive=False
                following.policy={'1':'baseline_fixed','2':'baseline_ready_priority','3':'dqn','4':'ppo'}[choice]
                result['animation']=dispatch(root,following)
        return result
    if args.demo_action=='play':
        from .playback import play
        selected=args.policy
        if args.interactive:
            options={'1':'baseline_fixed','2':'baseline_ready_priority','3':'dqn','4':'ppo'}
            selected=options.get(input('播放：1 顺序规则 2 就绪规则 3 最新DQN 4 最新PPO > ').strip(),'baseline_fixed')
        chosen=selected
        if selected in ['dqn','ppo']:
            found=runs(root,selected)
            if not found:raise ValueError('尚无本场景模型，请先短训练。')
            chosen=policy(root,args.run_id or found[0][2]['run_id'])
        env=AssemblyEnv('assembly_demo_v1',root=root);result=rollout(env,chosen);events=env.action_events
        result['policy_source']=getattr(chosen,'demo_checkpoint_info',{'rule':chosen})
        if not result['success']:raise ValueError('该策略未生成完整产品序列')
        return play(root,events,result,args.rate,selected)
    raise ValueError(args.demo_action)
