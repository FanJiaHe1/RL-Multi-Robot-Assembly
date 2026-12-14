"""View saved, trained V2 policies without modifying the frozen training model."""
from pathlib import Path
from datetime import datetime
from contextlib import redirect_stdout,redirect_stderr
import argparse,hashlib,io,json,os,shutil,sys,traceback

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
os.environ.setdefault('PYTHONUTF8','1')
for stream in (sys.stdout,sys.stderr):
    if hasattr(stream,'reconfigure'):stream.reconfigure(encoding='utf-8',errors='replace')
from filelock import FileLock,Timeout
from overnight_runner import read,write,csvout,live_pid
from src.demo_v2.frozen import verify

POINTER=ROOT/'.cache/trained_animation_view.json'
SCENARIO='assembly_demo_v2_900s'
DEMO=ROOT/'working_stations'/SCENARIO

def prepare():
    manifest=verify(ROOT)
    night=Path(read(ROOT/'.cache/latest_night.json')['result_folder'])
    state=read(night/'status.json',{})
    if state.get('status') in {'TRAINING','EVALUATING','REPLAYING'} and live_pid(state.get('pid')):
        raise RuntimeError('夜间任务仍在运行。请先等待结束或使用“请求停止夜间训练.cmd”。')
    jobs=read(night/'jobs.json') or state['jobs']
    folder=night/('训练后动画_'+datetime.now().strftime('%Y-%m-%d_%H-%M-%S'))
    folder.mkdir(parents=True);(folder/'动画证据').mkdir()
    write(folder/'原训练状态.json',state)
    from src.envs.assembly_env import AssemblyEnv
    from src.training.evaluate import rollout
    from src.training.train import _load_config
    from src.training.checkpointing import find_run,load_checkpoint,hashes
    from src.agents.masked_dqn import MaskedDQN
    from src.agents.maskable_ppo import SessionMaskablePPO
    env=AssemblyEnv(SCENARIO,root=ROOT)
    rows=[];candidates=[]
    baseline=rollout(env,'baseline_fixed',202)
    for job in jobs:
        if not job.get('run_id'):continue
        directory=find_run(ROOT,job['run_id']);meta=read(directory/'run.json')
        if meta['scenario']!=SCENARIO:raise RuntimeError('拒绝跨场景加载模型')
        config=_load_config(ROOT,meta['algorithm'],SCENARIO)
        for kind in ['best','latest']:
            path=directory/'checkpoints'/(kind+'.pt')
            if not path.exists():continue
            row={'algorithm':job['algo'],'seed':job['seed'],'run_id':job['run_id'],'checkpoint_kind':kind,'checkpoint':str(path)}
            try:
                payload=load_checkpoint(path,hashes(env,config));steps=payload['global_steps']
                if job['algo']=='dqn':
                    policy=MaskedDQN(env.observation_space.shape[0],env.action_space.n,config);policy.load_state_dict(payload['agent'])
                else:policy=SessionMaskablePPO.load(io.BytesIO(payload['model_zip']),env=env,device='cpu')
                result=rollout(env,policy,202);events=list(env.action_events)
                row.update(checkpoint_steps=steps,success=result['success'],model_makespan_s=result['modeled_makespan_s'],screws_completed=len(env.state.completed_screws),placements_completed=len(env.state.completed_placements),clamps_completed=len(env.state.completed_internal_clamps),inventory_remaining=sum(env.state.inventory.values()),invalid_actions=result['invalid_actions'],safety_rejections=result['safety_rejections'])
                if result['success'] and not result['invalid_actions'] and not result['safety_rejections'] and steps>0:
                    source={**row,'sha256':hashlib.sha256(path.read_bytes()).hexdigest(),'scenario_manifest_hash':manifest['manifest_hash']}
                    result['policy_source']=source
                    candidates.append({'label':job['algo'],'seed':job['seed'],'source':source,'result':result,'events':events})
                print(f"{job['algo'].upper()} 种子{job['seed']} {kind}：{steps}步，完整成功={result['success']}，模型周期={result['modeled_makespan_s']}",flush=True)
            except Exception as ex:
                row.update(success=False,error=repr(ex));print('该模型未能读取/评估：'+str(ex),flush=True)
            rows.append(row)
    env.close();csvout(folder/'已训练模型比较.csv',rows)
    if not candidates:raise RuntimeError('没有可完整回放的已训练模型；未用规则策略冒充强化学习')
    rank=lambda c:(c['result']['modeled_makespan_s'],-c['source']['checkpoint_steps'])
    selections={}
    for algo in ['dqn','ppo']:
        choices=[c for c in candidates if c['label']==algo]
        if choices:selections[algo]=min(choices,key=rank)
    selections['best']=min(candidates,key=rank)
    for label,value in selections.items():write(folder/(label+'_policy.json'),value)
    selected=selections['best']
    write(folder/'观看信息.json',{'folder':str(folder),'night_result':str(night),'scenario':SCENARIO,'manifest_hash':manifest['manifest_hash'],'baseline_model_s':baseline['modeled_makespan_s'],'selected_model':selected['source'],'training_status':state.get('status'),'note':'No additional training. Positive-step learned checkpoints only; all output times MODEL_ESTIMATED.'})
    write(POINTER,{'folder':str(folder),'manifest_hash':manifest['manifest_hash']})
    (folder/'如何观看.txt').write_text('双击项目目录的“播放强化学习装配动画.cmd”，自动播放选定训练模型。\n也可使用“播放DQN装配动画.cmd”或“播放PPO装配动画.cmd”。\nRoboDK中的.rdk文件保存3D工作站状态；动态动作由上述入口调用已冻结轨迹和训练模型的动作序列。\n本次没有追加训练，原训练失败日志保留。\n',encoding='utf-8')
    print('已准备训练后动画：'+str(folder),flush=True)
    return folder

def replay(algorithm='best',rate=5):
    manifest=verify(ROOT);pointer=read(POINTER,{})
    folder=Path(pointer['folder']) if pointer.get('manifest_hash')==manifest['manifest_hash'] else prepare()
    policy=read(folder/(algorithm+'_policy.json'))
    if not policy:raise RuntimeError('该算法没有通过完整装配评估的已训练模型')
    path=Path(policy['source']['checkpoint'])
    if hashlib.sha256(path.read_bytes()).hexdigest()!=policy['source']['sha256']:
        raise RuntimeError('所选检查点已经改变，请先重新准备回放')
    print(f"即将播放 {policy['label'].upper()}，种子{policy['seed']}，检查点{policy['source']['checkpoint_steps']}步。",flush=True)
    print("RoboDK将自动打开。",flush=True)
    # Preserve the previous accepted scene snapshots before playback writes its
    # standard output names. Original/immutable stations are never modified.
    backup=folder/'播放前工作站';backup.mkdir(exist_ok=True)
    for name in ['Assembly_Demo_v2_900s_Initial.rdk','Assembly_Demo_v2_900s_Completed.rdk']:
        if (DEMO/name).exists() and not (backup/name).exists():shutil.copy2(DEMO/name,backup/name)
    routing=DEMO/'data/session_root.json';previous=read(routing)
    write(routing,{'result_folder':str(folder)})
    try:
        from src.demo_v2.playback import play
        for attempt in range(2):
            try:
                result=play(ROOT,policy['events'],policy['result'],rate,policy_label='trained_'+policy['label']+'_seed_'+str(policy['seed']))
                break
            except ConnectionResetError:
                (folder/f'连接中断_{datetime.now():%H%M%S}_{attempt+1}.txt').write_text(traceback.format_exc(),encoding='utf-8')
                if attempt:raise
                print('RoboDK连接中断，重新连接并执行完整初始复位后重试一次。',flush=True)
        if result['status']!='ANIMATION_READY' or not result['reset_passed']:raise RuntimeError('动画或Reset未通过')
        station=DEMO/('Assembly_Demo_v2_RL_'+policy['label'].upper()+'_Completed.rdk')
        shutil.copy2(DEMO/'Assembly_Demo_v2_900s_Completed.rdk',station)
        result.update(station_file=str(station),trained_checkpoint=policy['source'])
        write(folder/('回放结果_'+policy['label']+'.json'),result)
        write(folder/'最近一次回放.json',result)
        print('训练后装配动画已完成。工作站文件：'+str(station),flush=True)
        return result
    finally:write(routing,previous)

def main():
    p=argparse.ArgumentParser(description='播放已保存的强化学习模型，不训练。')
    p.add_argument('--prepare',action='store_true');p.add_argument('--algorithm',choices=['best','dqn','ppo'],default='best');p.add_argument('--rate',type=float,default=5)
    a=p.parse_args()
    try:
        # Serialize against the night supervisor; the playback itself also takes
        # the existing exclusive simulation-operation and station ownership locks.
        with FileLock(str(ROOT/'.cache/overnight_runner.lock'),timeout=0):
            prepare() if a.prepare else replay(a.algorithm,a.rate)
        return 0
    except Timeout:print('已有训练或回放正在运行，请等待当前操作完成。',file=sys.stderr);return 3
    except Exception as ex:
        log=ROOT/'reports/Trained_Animation_Last_Error.txt';log.parent.mkdir(exist_ok=True);log.write_text(traceback.format_exc(),encoding='utf-8')
        print('回放未完成：'+str(ex)+'\n详细记录：'+str(log),file=sys.stderr);return 2
if __name__=='__main__':raise SystemExit(main())
