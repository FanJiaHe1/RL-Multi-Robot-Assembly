"""Detached local supervisor. No network/LLM calls; bounded workers and saves."""
from pathlib import Path
from datetime import datetime,timedelta,timezone
import argparse,csv,ctypes,hashlib,json,math,os,shutil,subprocess,sys,tempfile,time,traceback
from filelock import FileLock,Timeout

ROOT=Path(__file__).resolve().parent
SCENARIO='assembly_demo_v2_900s'
PYTHON=ROOT/'.venv/Scripts/python.exe'
LATEST=ROOT/'.cache/latest_night.json'
for stream in (sys.stdout,sys.stderr):
    if hasattr(stream,'reconfigure'):stream.reconfigure(encoding='utf-8',errors='replace')

def now():return datetime.now().astimezone().isoformat()
def read(p,default=None):
    try:return json.loads(Path(p).read_text(encoding='utf-8-sig'))
    except (FileNotFoundError,json.JSONDecodeError):return default
def write(p,value):
    p=Path(p);p.parent.mkdir(parents=True,exist_ok=True)
    fd,tmp=tempfile.mkstemp(dir=p.parent,prefix=p.name,suffix='.tmp')
    try:
        with os.fdopen(fd,'w',encoding='utf-8') as f:json.dump(value,f,ensure_ascii=False,indent=2);f.flush();os.fsync(f.fileno())
        os.replace(tmp,p)
    finally:
        if Path(tmp).exists():Path(tmp).unlink()
def csvout(p,rows,fields=None):
    p=Path(p);p.parent.mkdir(parents=True,exist_ok=True)
    fields=fields or list(dict.fromkeys(k for row in rows for k in row)) or ['status']
    with p.open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=fields,extrasaction='ignore');w.writeheader()
        for row in rows:w.writerow({k:'NA' if row.get(k) is None else json.dumps(row[k],ensure_ascii=False) if isinstance(row[k],(list,dict)) else row[k] for k in fields})
def csvin(p):
    if not Path(p).exists():return []
    with Path(p).open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def event(folder,kind,**data):
    with (folder/'supervisor_events.jsonl').open('a',encoding='utf-8') as f:f.write(json.dumps(dict(time=now(),event=kind,**data),ensure_ascii=False)+'\n')
    print(now(),kind,json.dumps(data,ensure_ascii=False),flush=True)
def live_pid(pid):
    if not pid:return False
    from ctypes import wintypes
    ctypes.windll.kernel32.OpenProcess.restype=wintypes.HANDLE
    ctypes.windll.kernel32.GetExitCodeProcess.argtypes=[wintypes.HANDLE,ctypes.POINTER(ctypes.c_ulong)]
    ctypes.windll.kernel32.CloseHandle.argtypes=[wintypes.HANDLE]
    handle=ctypes.windll.kernel32.OpenProcess(0x1000,False,int(pid))
    if not handle:return False
    code=ctypes.c_ulong();ok=ctypes.windll.kernel32.GetExitCodeProcess(handle,ctypes.byref(code));ctypes.windll.kernel32.CloseHandle(handle)
    return bool(ok and code.value==259)
def current_folder():
    data=read(LATEST)
    if not data:raise RuntimeError('尚未启动夜间训练')
    return Path(data['result_folder'])
def status():
    folder=current_folder();s=read(folder/'status.json',{});s['process_alive']=live_pid(s.get('pid'));return s
def request_stop():
    folder=current_folder();(folder/'STOP_REQUEST').write_text(now(),encoding='utf-8')
    return {'status':'STOP_REQUESTED','result_folder':str(folder),'message':'将在完整更新边界保存，并生成已有结果报告。'}

def show_status(s=None):
    s=s or status();p=s.get('training_progress',{});t=p.get('policy_makespan_s')
    print('夜间训练状态：'+str(s.get('status'))+'；进程'+('运行中' if s.get('process_alive',live_pid(s.get('pid'))) else '已结束'))
    print(f"PID：{s.get('pid')}；算法：{s.get('algorithm','NA')}；种子：{s.get('seed','NA')}；累计步数：{p.get('total_steps','NA')}")
    print(f"开始：{s.get('runner_started_at','NA')}\n计划训练截止：{s.get('planned_deadline','NA')}\n最近心跳：{s.get('heartbeat','NA')}")
    print(f"最近评估模型周期：{t if t is not None else '待评估'} 秒；距900秒：{max(0,t-900) if t is not None else 'NA'} 秒")
    print('结果目录：'+str(s.get('result_folder'))+'\n晨间报告：晨间报告_CN.md；日志：console.log')
    if s.get('error'):print('异常：'+s['error'])

def validate_hours(hours):
    if not math.isfinite(hours) or hours<=0 or hours>24:raise ValueError('hours must be finite and within (0,24]')

def launch(hours=10,folder=None,smoke=False):
    with FileLock(str(ROOT/'.cache/overnight_launch.lock'),timeout=0):
        return _launch(hours,folder,smoke)

def _launch(hours=10,folder=None,smoke=False):
    validate_hours(hours)
    from src.demo_v2.frozen import verify
    manifest=verify(ROOT)
    lock=FileLock(str(ROOT/'.cache/overnight_runner.lock'),timeout=0)
    try:
        with lock:pass
    except Timeout:raise RuntimeError('已有夜间训练进程，请使用“查看夜间状态”。')
    if folder is None:
        prepared=Path(read(ROOT/'working_stations/assembly_demo_v2_900s/data/session_root.json')['result_folder'])
        if not read(prepared/'status.json',{}).get('runner_started_at'):folder=prepared
        else:
            folder=ROOT/'训练结果/夜间优化'/datetime.now().strftime('%Y-%m-%d_%H-%M-%S')
            folder.mkdir(parents=True)
            for p in prepared.iterdir():
                if p.suffix in {'.csv','.md'} and p.name not in {'训练会话.csv','评估历史.csv','算法对比.csv','晨间报告_CN.md'}:shutil.copy2(p,folder/p.name)
            shutil.copy2(prepared/'工程阶段.json',folder/'工程阶段.json')
            shutil.copytree(prepared/'配置快照',folder/'配置快照')
    folder=Path(folder).resolve();folder.mkdir(parents=True,exist_ok=True)
    for n in ['模型索引','动画证据','训练会话']: (folder/n).mkdir(exist_ok=True)
    cmd=[str(PYTHON),str(ROOT/'overnight_runner.py'),'run','--hours',str(hours),'--folder',str(folder)]
    if smoke:cmd.append('--smoke')
    env=dict(os.environ,PYTHONUTF8='1',PYTHONIOENCODING='utf-8')
    with (folder/'console.log').open('a',encoding='utf-8') as log:
        proc=subprocess.Popen(cmd,cwd=ROOT,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,env=env,
            creationflags=subprocess.DETACHED_PROCESS|subprocess.CREATE_NEW_PROCESS_GROUP)
    write(LATEST,{'pid':proc.pid,'result_folder':str(folder),'launched_at':now()})
    for _ in range(150):
        state=read(folder/'status.json',{})
        # Windows venv python.exe is a launcher; the interpreter has its own
        # PID. Wait for the actual supervisor's heartbeat, not launcher equality.
        if state.get('runner_started_at') and state.get('pid') and live_pid(state['pid']):break
        if proc.poll() is not None:raise RuntimeError('Night supervisor failed at startup; see '+str(folder/'console.log'))
        time.sleep(.1)
    supervisor_pid=state.get('pid',proc.pid)
    write(LATEST,{'pid':supervisor_pid,'launcher_pid':proc.pid,'result_folder':str(folder),'launched_at':now()})
    (ROOT/'训练结果/夜间优化/最近一次结果.txt').write_text(str(folder)+'\nPID: '+str(supervisor_pid)+'\n打开 晨间报告_CN.md 查看自动总结。\n',encoding='utf-8')
    return {'status':'LAUNCHED','pid':supervisor_pid,'launcher_pid':proc.pid,'result_folder':str(folder),'hours':hours,'manifest_hash':manifest['manifest_hash']}

def worker(request):
    req=read(request);folder=Path(req['folder']);result_path=Path(req['response'])
    os.environ.update(RL_NIGHT_RESULT=str(folder),RL_NIGHT_ACTIVE=str(folder/'active_worker.json'),RL_STOP_FILE=str(folder/'STOP_REQUEST'),PYTHONUTF8='1')
    try:
        from src.demo_v2.frozen import verify
        verify(ROOT)
        if req['operation']=='train':
            from src.training.train import train,resume
            result=resume(ROOT,req['run_id'],minutes=req['seconds']/60) if req.get('run_id') else train(ROOT,req['algo'],SCENARIO,minutes=req['seconds']/60,seed=req['seed'])
            write(result_path,{'status':'OK','run_id':result['run_id'],'result_folder':result['result_folder'],'session':result['last_session']})
        elif req['operation']=='evaluate':
            evaluate_all(folder,req['jobs']);write(result_path,{'status':'OK'})
        elif req['operation']=='replay':
            best=read(folder/'best_policy.json')
            from src.demo_v2.playback import play
            # Only the active run's dynamic destination changes, never a model.
            write(ROOT/'working_stations/assembly_demo_v2_900s/data/session_root.json',{'result_folder':str(folder)})
            result=play(ROOT,best['events'],best['result'],rate=5,policy_label='night_best_'+best['label'])
            write(folder/'最终动画结果.json',result);write(result_path,{'status':'OK','replay':result})
        else:raise ValueError('Unknown worker operation')
        return 0
    except BaseException as ex:
        write(result_path,{'status':'FAILED','error':repr(ex),'traceback':traceback.format_exc()});traceback.print_exc();return 2

def evaluate_all(folder,jobs):
    from src.envs.assembly_env import AssemblyEnv
    from src.training.evaluate import rollout,evaluate
    from src.training.checkpointing import find_run,load_checkpoint,hashes
    from src.training.train import _load_config
    from src.agents.masked_dqn import MaskedDQN
    from src.agents.maskable_ppo import SessionMaskablePPO
    import io
    rows=[];best=None
    def collect(label,result,events,**extra):
        nonlocal best
        value={'method':label,**extra,'success':result['success'],'model_makespan_s':result.get('modeled_makespan_s'),'invalid_actions':result.get('invalid_actions'),'safety_rejections':result.get('safety_rejections'),'evidence_level':'MODEL_ESTIMATED','physical_time_s':None}
        rows.append(value)
        if result['success'] and not result['invalid_actions'] and not result['safety_rejections']:
            # Include the competent rule in final selection; never replace it
            # with a slower learned result merely to display an RL label.
            if best is None or result['modeled_makespan_s']<=best['result']['modeled_makespan_s']+1e-9:
                best={'label':label,'result':result,'events':list(events),**extra}
    env=AssemblyEnv(SCENARIO,root=ROOT)
    for kind in ['baseline_fixed','baseline_ready_priority','baseline_path_heuristic']:
        result=rollout(env,kind,202);collect(kind,result,env.action_events)
    baseline=rows[0]['model_makespan_s']
    for job in jobs:
        if not job.get('run_id'):continue
        directory=find_run(ROOT,job['run_id']);meta=read(directory/'run.json')
        if not (directory/'checkpoints/best.pt').exists():
            rows.append({'method':job['algo'],'seed':job['seed'],'success':False,'error':'No successful checkpoint','run_id':job['run_id']});continue
        evaluated=evaluate(ROOT,job['run_id'],split='test',checkpoint='best')
        config=_load_config(ROOT,meta['algorithm'],SCENARIO);payload=load_checkpoint(directory/'checkpoints/best.pt',hashes(env,config))
        if meta['algorithm']=='masked_dqn':policy=MaskedDQN(env.observation_space.shape[0],env.action_space.n,config);policy.load_state_dict(payload['agent'])
        else:policy=SessionMaskablePPO.load(io.BytesIO(payload['model_zip']),env=env,device='cpu')
        result=rollout(env,policy,202);collect(job['algo'],result,env.action_events,seed=job['seed'],run_id=job['run_id'],checkpoint=str(directory/'checkpoints/best.pt'),steps=payload['global_steps'])
    for row in rows:
        t=row.get('model_makespan_s');row['vs_v2_rule_pct']=100*(baseline-t)/baseline if t is not None else None;row['vs_v1_total_pct']=100*(1657.3230970751513-t)/1657.3230970751513 if t is not None else None
    csvout(folder/'算法对比.csv',rows);write(folder/'final_evaluation.json',{'rows':rows,'note':'Deterministic fixed scene; different evaluation seeds do not establish generalization.'})
    if best:
        write(folder/'best_policy.json',best);csvout(folder/'最佳动作时间线.csv',best['events'])
        attribution=csvin(folder/'工程改进归因.csv')
        for row in attribution:
            if row.get('stage')=='V2-Policy':row.update(cycle_s=best['result']['modeled_makespan_s'],source='Best complete independently evaluated option: '+best['label']+'; engineering gain excluded from RL gain')
        if attribution:csvout(folder/'工程改进归因.csv',attribution)
    env.close()

def prune_owned_checkpoints(folder,job):
    if not job.get('run_id'):return
    from src.training.checkpointing import find_run
    run=find_run(ROOT,job['run_id']).resolve();meta=read(run/'run.json',{})
    if meta.get('scenario')!=SCENARIO or meta.get('run_id')!=job['run_id']:raise RuntimeError('Refusing checkpoint pruning outside this V2 run')
    versions=sorted((run/'sessions').glob('*/checkpoint.pt'),key=lambda p:p.stat().st_mtime)
    for path in versions[:-2]:
        resolved=path.resolve()
        if not resolved.is_relative_to(run/'sessions') or resolved.name!='checkpoint.pt':raise RuntimeError('Invalid rolling checkpoint target')
        write(path.parent/'checkpoint_retired.json',{'reason':'Bounded rolling replay-buffer backup; metadata/CSV retained','latest':str(run/'checkpoints/latest.pt'),'best':str(run/'checkpoints/best.pt')})
        path.unlink();event(folder,'ROLLING_BACKUP_RETIRED',path=str(path))
    index={'algorithm':job['algo'],'seed':job['seed'],'run_id':job['run_id'],'latest':str(run/'checkpoints/latest.pt'),'best':str(run/'checkpoints/best.pt'),'final':str(versions[-1]) if versions else None,'retained_session_backups':2}
    write(folder/'模型索引'/f"{job['algo']}_{job['seed']}.json",index)

def report(folder,state,jobs):
    sessions=[];evaluations=[]
    for job in jobs:
        if not job.get('run_id'):continue
        matches=list((ROOT/'runs/assembly').glob(job['run_id']+'/run.json'))
        if not matches:continue
        d=matches[0].parent
        sessions.extend(dict(x,algorithm=job['algo'],seed=job['seed']) for x in csvin(d/'sessions.csv'))
        evaluations.extend(dict(x,algorithm=job['algo'],training_seed=job['seed'],run_id=job['run_id']) for x in csvin(d/'evaluations.csv'))
    csvout(folder/'训练会话.csv',sessions);csvout(folder/'评估历史.csv',evaluations)
    stages=read(folder/'工程阶段.json',{});evaluation=read(folder/'final_evaluation.json',{});best=read(folder/'best_policy.json',{});replay=read(folder/'最终动画结果.json',{})
    learned=[r for r in evaluation.get('rows',[]) if r.get('method') in ['dqn','ppo']]
    model_time=best.get('result',{}).get('modeled_makespan_s',stages.get('V2_Path_s'))
    local=csvin(folder/'各螺钉分段耗时.csv');local_times=[float(x['local_fastening_s']) for x in local]
    activity=sum(float(x.get('train_wall_s') or 0) for x in sessions)
    algo_best={a:min([x['model_makespan_s'] for x in learned if x['method']==a and x.get('success') and x.get('model_makespan_s') is not None],default=None) for a in ['dqn','ppo']}
    success_rate=sum(bool(x.get('success')) for x in learned)/len(learned) if learned else None
    body=f"# 夜间优化与训练报告\n\n状态：{state['status']}。更新时间：{now()}。\n\n"
    body+=f"- **900秒目标：{'模型达到' if model_time is not None and model_time<=900 else '尚未达到'}**；差值 {max(0,model_time-900) if model_time is not None else 'NA'} 秒。\n"
    body+=f"- 最佳完整模型时间：{model_time if model_time is not None else 'NA'} 秒；规则：{stages.get('V2_Rule_s',stages.get('V2_Path_s','NA'))} 秒。\n"
    body+=f"- DQN：{algo_best['dqn'] if algo_best['dqn'] is not None else '待评估'} 秒；PPO：{algo_best['ppo'] if algo_best['ppo'] is not None else '待评估'} 秒；最终独立配置完整评估成功率：{str(round(success_rate*100,2))+'%' if success_rate is not None else '待评估'}。\n"
    body+=f"- 32颗外装螺钉：保留；局部紧固全部≤5秒：{len(local_times)==32 and max(local_times)<=5 if local_times else '见工程验收'}；最大 {max(local_times) if local_times else 'NA'} 秒。\n"
    body+=f"- 已完成会话的实际训练活动时间：{activity:.2f} 秒；总训练实验墙钟：{state.get('experiment_wall_s',0):.2f} 秒（运行中会话另见status.json）。\n"
    body+=f"- 最终最佳方案动画：{replay.get('status','尚未执行')}；初始完整规则动画：见工程动画验收.json。\n"
    body+='- **明早双击本目录的 晨间报告_CN.md**；双击项目目录“查看夜间状态.cmd”可查看实时状态与结果位置。\n\n'
    body+=f"场景 {SCENARIO}，ASSEMBLY_DEMO / MODEL_ESTIMATED。实机周期、扭矩、预紧力均未验证；第四处 H2.5 仍为局部夹具驱动头概念。\n\n"
    body+=f"V1 规则：1657.323097 s；V2-Speed：{stages.get('V2_Speed_s','NA')} s；V2-Path：{stages.get('V2_Path_s','NA')} s；当前最好完整模型周期：{model_time} s。\n\n"
    body+=f"900 秒目标：{'模型达到' if model_time is not None and model_time<=900 else '尚未达到'}。动画最终回放：{replay.get('status','尚未执行/见预验收动画')}。模型速度为既有仿真参考的70%，不是厂家实测最大速度。\n\n"
    body+=f"训练计划开始：{state.get('runner_started_at','NA')}；计划截止：{state.get('planned_deadline','NA')}；训练实验墙钟 {state.get('experiment_wall_s',0):.2f} s。包含子进程启动、会话内评估和保存；末尾动画与报表另计。\n\n"
    body+='| 算法 | 种子 | 实验墙钟秒 | 状态 | 实验编号 |\n|---|---:|---:|---|---|\n'
    for j in jobs:body+=f"| {j['algo']} | {j['seed']} | {j.get('consumed_s',0):.2f} | {j.get('status','PENDING')} | {j.get('run_id','NA')} |\n"
    body+='\n工程收益与算法收益分列于 工程改进归因.csv 和 算法对比.csv。规则使用最快已检查路线；没有故意降低规则基线。不同种子只检验固定场景的学习稳定性，不是独立泛化测试。\n\n'
    for r in learned:body+=f"- {r['method']} seed={r['seed']}：完整成功={r['success']}，周期={r.get('model_makespan_s')} s，相对 V2 规则={r.get('vs_v2_rule_pct')}%。\n"
    if model_time is not None and model_time>900:
        times=collections_for_report(folder)
        body+='\n当前前三个耗时宏：'+ '；'.join(f"{name} {seconds:.3f}s" for name,seconds in times[:3])+'。现有路线选择不足以消除全部差距，仍需进一步改变取钉布局、带料路径或验证准备动作重叠。\n'
    if state.get('error'):body+='\n异常：'+state['error']+'\n'
    if state.get('stopped_by_user'):body+='\n用户请求停止，已在可用安全边界保存。未用完预算不计为完整夜间训练。\n'
    body+='\n详细结果：各工序耗时.csv、各螺钉分段耗时.csv、训练会话.csv、评估历史.csv、最佳动作时间线.csv；模型索引/ 指向每个新实验的 latest、best 和最终版本。旧 v1 及其模型没有续训或覆盖。\n'
    (folder/'晨间报告_CN.md').write_text(body,encoding='utf-8')

def collections_for_report(folder):
    totals={}
    for row in csvin(folder/'各工序耗时.csv'):totals[row['task']]=totals.get(row['task'],0)+float(row['duration_s'])
    return sorted(totals.items(),key=lambda x:x[1],reverse=True)

def supervise(hours,folder,smoke=False):
    validate_hours(hours);folder=Path(folder).resolve();folder.mkdir(parents=True,exist_ok=True)
    from src.demo_v2.frozen import verify
    manifest=verify(ROOT)
    with FileLock(str(ROOT/'.cache/overnight_runner.lock'),timeout=0):
        started=time.monotonic();deadline=started+hours*3600;wall_start=datetime.now().astimezone()
        jobs=[{'algo':a,'seed':s,'consumed_s':0.,'failures':0,'status':'PENDING'} for s in ([7] if smoke else [7,17,27]) for a in ['dqn','ppo']]
        budget=hours*3600/len(jobs);session_seconds=12 if smoke else 1200
        state={'status':'PREPARING','pid':os.getpid(),'runner_started_at':wall_start.isoformat(),'planned_deadline':(wall_start+timedelta(hours=hours)).isoformat(),'hours':hours,'scenario':SCENARIO,'result_folder':str(folder),'manifest_hash':manifest['manifest_hash'],'smoke_test':smoke}
        sleep_inhibited=False;active_process=None
        class Power(ctypes.Structure):_fields_=[('ACLineStatus',ctypes.c_byte),('BatteryFlag',ctypes.c_byte),('BatteryLifePercent',ctypes.c_byte),('SystemStatusFlag',ctypes.c_byte),('BatteryLifeTime',ctypes.c_ulong),('BatteryFullLifeTime',ctypes.c_ulong)]
        def heartbeat():
            nonlocal sleep_inhibited
            p=Power();ctypes.windll.kernel32.GetSystemPowerStatus(ctypes.byref(p))
            if p.ACLineStatus==1 and not sleep_inhibited:sleep_inhibited=bool(ctypes.windll.kernel32.SetThreadExecutionState(0x80000001))
            if p.ACLineStatus!=1 and sleep_inhibited:ctypes.windll.kernel32.SetThreadExecutionState(0x80000000);sleep_inhibited=False
            state.update(heartbeat=now(),experiment_wall_s=min(time.monotonic()-started,max(0,state.get('training_ended_elapsed_s',time.monotonic()-started))),jobs=jobs,sleep_inhibition_on_ac=sleep_inhibited,disk_free_gb=round(shutil.disk_usage(ROOT).free/1024**3,2))
            active=read(folder/'active_worker.json',{})
            if active.get('run_directory'):state['training_progress']=read(Path(active['run_directory'])/'runtime_progress.json',{})
            write(folder/'status.json',state)
        def child(req,phase,timeout_s):
            nonlocal active_process
            stamp=datetime.now().strftime('%H%M%S_%f');req.update(folder=str(folder),response=str(folder/f'worker_{stamp}_result.json'))
            request=folder/f'worker_{stamp}_request.json';write(request,req);write(folder/'active_worker.json',{})
            with (folder/'console.log').open('a',encoding='utf-8') as log:
                proc=subprocess.Popen([str(PYTHON),str(ROOT/'overnight_runner.py'),'worker','--request',str(request)],cwd=ROOT,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,env=dict(os.environ,PYTHONUTF8='1',PYTHONIOENCODING='utf-8'),creationflags=subprocess.CREATE_NO_WINDOW)
                active_process=proc
                state.update(status=phase,child_pid=proc.pid,current_task=req['operation'],algorithm=req.get('algo'),seed=req.get('seed'));began=time.monotonic();last_verify=began
                event(folder,'WORKER_START',pid=proc.pid,operation=req['operation'],algorithm=req.get('algo'),seed=req.get('seed'))
                while proc.poll() is None:
                    heartbeat()
                    if state['disk_free_gb']<2:(folder/'STOP_REQUEST').write_text('LOW_DISK',encoding='utf-8');state['error']='LOW_DISK'
                    if time.monotonic()-last_verify>=60:
                        try:verify(ROOT)
                        except Exception as exc:(folder/'STOP_REQUEST').write_text('FROZEN_MODEL_CHANGED',encoding='utf-8');state['error']=str(exc)
                        last_verify=time.monotonic()
                    if req['operation']=='train' and time.monotonic()>=deadline-5:(folder/'BUDGET_STOP').write_text(now(),encoding='utf-8')
                    if (folder/'BUDGET_STOP').exists() and req['operation']=='train':(folder/'STOP_REQUEST').write_text('BUDGET_END',encoding='utf-8')
                    if time.monotonic()-began>timeout_s:
                        (folder/'STOP_REQUEST').write_text('WORKER_TIMEOUT',encoding='utf-8');state['error']='Worker exceeded bounded timeout'
                        try:proc.wait(timeout=30)
                        except subprocess.TimeoutExpired:proc.terminate();proc.wait(timeout=15)
                        break
                    time.sleep(2 if smoke else 5)
                result=read(req['response'],{'status':'FAILED','error':'Worker exited without result','returncode':proc.returncode})
                active_process=None
                state['child_pid']=None;event(folder,'WORKER_END',operation=req['operation'],returncode=proc.returncode,result_status=result['status'])
                return result,time.monotonic()-began
        try:
            heartbeat();report(folder,state,jobs);event(folder,'RUN_STARTED',hours=hours,jobs=len(jobs))
            while time.monotonic()<deadline-8 and any(j['consumed_s']<budget-8 for j in jobs):
                if (folder/'STOP_REQUEST').exists():break
                for job in jobs:
                    remaining=min(budget-job['consumed_s'],deadline-time.monotonic())
                    if remaining<8 or (folder/'STOP_REQUEST').exists():continue
                    seconds=max(1,min(session_seconds,remaining-5));job['status']='TRAINING';began=time.monotonic()
                    result,elapsed=child({'operation':'train','algo':job['algo'],'seed':job['seed'],'run_id':job.get('run_id'),'seconds':seconds},'TRAINING',seconds+120)
                    job['consumed_s']+=time.monotonic()-began
                    active=read(folder/'active_worker.json',{});job['run_id']=result.get('run_id') or active.get('run_id') or job.get('run_id')
                    if result['status']!='OK':
                        job['failures']+=1;job['status']='RETRY_PENDING';event(folder,'SESSION_FAILED',job=job,result=result)
                        if job['failures']>2:raise RuntimeError('Worker failed more than two retries: '+str(result.get('error')))
                    else:
                        job['status']='SAVED';prune_owned_checkpoints(folder,job)
                    write(folder/'jobs.json',jobs);heartbeat();report(folder,state,jobs)
            state['training_ended_elapsed_s']=time.monotonic()-started
            stop_text=(folder/'STOP_REQUEST').read_text(encoding='utf-8') if (folder/'STOP_REQUEST').exists() else ''
            state['stopped_by_user']=bool(stop_text and stop_text not in {'BUDGET_END','LOW_DISK','WORKER_TIMEOUT','FROZEN_MODEL_CHANGED'})
            result,_=child({'operation':'evaluate','jobs':jobs},'EVALUATING',300)
            if result['status']!='OK':raise RuntimeError('Final evaluation failed: '+str(result.get('error')))
            if not smoke and read(folder/'best_policy.json'):
                result,_=child({'operation':'replay'},'REPLAYING',2400)
                if result['status']!='OK':state['error']='Final replay failed: '+str(result.get('error'))
            state['status']='PARTIAL' if state.get('error') or state.get('stopped_by_user') else 'COMPLETED'
            for j in jobs:j['status']='COMPLETED' if j['consumed_s']>=budget-8 else 'PARTIAL'
        except BaseException as exc:
            if active_process is not None and active_process.poll() is None:
                (folder/'STOP_REQUEST').write_text('SUPERVISOR_ERROR',encoding='utf-8')
                try:active_process.wait(timeout=90)
                except subprocess.TimeoutExpired:active_process.terminate();active_process.wait(timeout=15)
            state.update(status='FAILED',error=repr(exc));(folder/'supervisor_error.txt').write_text(traceback.format_exc(),encoding='utf-8');event(folder,'RUN_FAILED',error=repr(exc))
        finally:
            state.setdefault('training_ended_elapsed_s',time.monotonic()-started);state['finished_at']=now();heartbeat();report(folder,state,jobs)
            if sleep_inhibited:ctypes.windll.kernel32.SetThreadExecutionState(0x80000000)
            state['sleep_inhibition_on_ac']=False;write(folder/'status.json',state);event(folder,'RUN_FINISHED',status=state['status'])
        return state

def main():
    p=argparse.ArgumentParser();p.add_argument('operation',choices=['run','worker','launch','status','stop']);p.add_argument('--hours',type=float,default=10);p.add_argument('--folder');p.add_argument('--request');p.add_argument('--smoke',action='store_true');a=p.parse_args()
    if a.operation=='worker':return worker(a.request)
    result=supervise(a.hours,a.folder,a.smoke) if a.operation=='run' else launch(a.hours,a.folder,a.smoke) if a.operation=='launch' else status() if a.operation=='status' else request_stop()
    print(json.dumps(result,ensure_ascii=False,indent=2));return 2 if result.get('status')=='FAILED' else 0
if __name__=='__main__':raise SystemExit(main())
