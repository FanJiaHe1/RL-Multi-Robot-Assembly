"""Export one demo training session using the existing session infrastructure."""
from pathlib import Path
import json,shutil
from src.reporting.session_results import write_csv,write_text

def export_session(session):
    row=session.row;folder=session.folder;root=session.root
    snapshot=folder/'配置快照';snapshot.mkdir(exist_ok=True)
    for name in ['assembly_demo_v1.yaml','dqn.yaml','ppo.yaml','evaluation.yaml']:
        p=root/'config'/name
        if p.exists():shutil.copy2(p,snapshot/name)
    shutil.copy2(folder/'每回合数据.csv',folder/'episodes.csv')
    shutil.copy2(folder/'评估对比.csv',folder/'evaluations.csv')
    write_csv(folder/'session.csv',list(row),[row])
    comparisons=[{'algorithm':row['algorithm'],'scenario':'assembly_demo_v1','success_rate':row.get('eval_success_rate'),
        'rule_model_time_s':row.get('baseline_makespan_s'),'policy_model_time_s':row.get('policy_makespan_s'),
        'improvement_pct':row.get('improvement_pct'),'evidence':'ASSEMBLY_DEMO / MODEL_ESTIMATED','physical_production_time_s':None}]
    write_csv(folder/'comparisons.csv',list(comparisons[0]),comparisons)
    p=root/'working_stations/assembly_demo_v1/data/duration_model.csv'
    if p.exists():shutil.copy2(p,folder/'duration_model.csv')
    events=[]
    if session.evaluations:
        ev=session.evaluations[-1];trace=ev.get('action_trace',[])
        if trace:
            from src.envs.assembly_env import AssemblyEnv
            env=AssemblyEnv('assembly_demo_v1',root=root);env.reset()
            for action in trace:
                _,_,done,trunc,_=env.step(int(action))
                if done or trunc:break
            events=env.action_events;env.close()
            write_text(folder/'policy_trace.json',json.dumps(trace))
    fields=list(dict.fromkeys(k for e in events for k in e)) or ['action_id','task_id','start_process_s','end_process_s']
    write_csv(folder/'action_timeline.csv',fields,events)
    text=(f"场景：assembly_demo_v1\n证据：ASSEMBLY_DEMO / MODEL_ESTIMATED\n物理性能未验证，实机时间 NA\n"
        f"算法：{row['algorithm']}\n状态：{row['status']}\n本次训练时间：{row.get('train_wall_s')} 秒\n"
        f"累计训练时间：{row.get('cumulative_train_wall_s')} 秒\n规则模型时间：{row.get('baseline_makespan_s')} 秒\n"
        f"策略模型时间：{row.get('policy_makespan_s')} 秒\n完成率：{row.get('eval_success_rate')}\n同条件改善率：{row.get('improvement_pct')}%\n"
        f"动画播放时间：NA（训练不逐回合播放）\n模型位置及续训命令见 模型位置.txt\n")
    write_text(folder/'本次总结.txt',text)
    demo=root/'working_stations/assembly_demo_v1'
    pointer=demo/'latest_animation.json'
    evidence=json.loads(pointer.read_text(encoding='utf-8-sig')).get('folder') if pointer.exists() else str(demo/'evidence')
    write_text(folder/'动画证据路径.txt',str(evidence)+'\n动画完成情况以其中 animation_result.json 为准；模型完成不代表动画完成。\n')

