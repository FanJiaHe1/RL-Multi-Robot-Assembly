"""Portable entry points around the unchanged, hash-pinned research implementation."""
from pathlib import Path
from datetime import datetime
import argparse, csv, io, json, os, shutil, sys, traceback, uuid, hashlib, subprocess
ROOT=Path(__file__).resolve().parents[1]
RL=ROOT/'RL'
SCENARIO='assembly_demo_v2_900s'
DEMO=RL/'working_stations'/SCENARIO
sys.path.insert(0,str(RL));sys.dont_write_bytecode=True
for stream in (sys.stdout,sys.stderr):
    if hasattr(stream,'reconfigure'):stream.reconfigure(encoding='utf8',errors='replace')
def read(p):return json.loads(Path(p).read_text(encoding='utf-8-sig'))
def write(p,value):
    p=Path(p);p.parent.mkdir(parents=True,exist_ok=True)
    p.write_text(json.dumps(value,ensure_ascii=False,indent=2),encoding='utf8')
def digest(p):
    h=hashlib.sha256()
    with Path(p).open('rb') as f:
        for chunk in iter(lambda:f.read(1024*1024),b''):h.update(chunk)
    return h.hexdigest()
def csvout(p,rows):
    p=Path(p);p.parent.mkdir(parents=True,exist_ok=True)
    with p.open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for row in rows for k in row)));w.writeheader();w.writerows(rows)
def result_dir(label):
    p=RL/'训练结果'/'交付运行'/(datetime.now().strftime('%Y-%m-%d_%H-%M-%S')+'_'+label+'_'+uuid.uuid4().hex[:6]);p.mkdir(parents=True)
    return p
def robodk_executable(required=False):
    saved=ROOT/'Environment/local_settings.json';setting=read(saved) if saved.exists() else {}
    options=[os.environ.get('IAR_ROBODK_EXE'),setting.get('robodk_executable'),shutil.which('RoboDK.exe')]
    try:
        import winreg
        for key in [winreg.HKEY_LOCAL_MACHINE,winreg.HKEY_CURRENT_USER]:
            try:
                with winreg.OpenKey(key,r'SOFTWARE\RoboDK') as k:options.append(str(Path(winreg.QueryValueEx(k,'INSTDIR')[0])/'bin/RoboDK.exe'))
            except OSError:pass
    except ImportError:pass
    for drive in ['C','D','E','F','G']:
        options += [drive+':/RoboDK/bin/RoboDK.exe',drive+':/Program Files/RoboDK/bin/RoboDK.exe']
    for option in options:
        if option and Path(option).is_file():return str(Path(option).resolve())
    if required:raise FileNotFoundError('未找到 RoboDK。先运行 Environment/设置环境.cmd，或设置 IAR_ROBODK_EXE 为 RoboDK.exe 完整路径。')
    return ''
def configure():
    import yaml
    os.chdir(RL)
    (RL/'.cache').mkdir(exist_ok=True)
    os.environ['PYTHONUTF8']='1';os.environ['PYTHONIOENCODING']='utf-8';os.environ['PYTHONDONTWRITEBYTECODE']='1'
    os.environ['MPLCONFIGDIR']=str(RL/'.cache/matplotlib');os.environ['TORCH_HOME']=str(RL/'.cache/torch')
    exe=robodk_executable()
    profiles=[(RL,20523),(RL/'working_stations/ra3_rev2_20261115/bootstrap',20524),(RL/'working_stations/ra3_rev2_20261115/runtime',20525),(RL/'working_stations/ra3_rev3',20526),(RL/'working_stations/assembly_demo_v1',20527),(DEMO,20528)]
    for base,port in profiles:
        p=base/'config/paths.yaml'
        if not p.exists():continue
        data=yaml.safe_load(p.read_text(encoding='utf8'));data.update(robodk_executable=exe,robodk_port=port)
        p.write_text(yaml.safe_dump(data,sort_keys=False,allow_unicode=True),encoding='utf8')
    for p in [*(RL/'working_stations').rglob('Environment/local_settings.json'),ROOT/'SB_IAR_ScrewFeed/Environment/local_settings.json']:
        if not p.exists():continue
        data=read(p);data.update(robodk_exe=exe,python_exe=sys.executable,api_host='127.0.0.1')
        write(p,data)
    # Runtime pointers are recreated locally; the original evidence is not rewritten.
    for scene in ['assembly_demo_v1',SCENARIO]:
        pointer=RL/'working_stations'/scene/'data/session_root.json'
        folder=RL/'训练结果'/'交付运行'/('generator_'+scene);folder.mkdir(parents=True,exist_ok=True)
        write(pointer,{'result_folder':str(folder)})
    from src.demo_v2.frozen import verify
    verify(RL)
    return exe
def load_policy(row,kind='best'):
    from src.envs.assembly_env import AssemblyEnv
    from src.training.train import _load_config
    from src.training.checkpointing import load_checkpoint,hashes
    from src.agents.masked_dqn import MaskedDQN
    from src.agents.maskable_ppo import SessionMaskablePPO
    env=AssemblyEnv(row['scenario'],root=RL);config=_load_config(RL,row['algorithm'],row['scenario'])
    checkpoint=ROOT/row[kind];payload=load_checkpoint(checkpoint,hashes(env,config))
    if row['algorithm']=='dqn':
        policy=MaskedDQN(env.observation_space.shape[0],env.action_space.n,config);policy.load_state_dict(payload['agent'])
    else:policy=SessionMaskablePPO.load(io.BytesIO(payload['model_zip']),env=env,device='cpu')
    return env,policy,payload,checkpoint
def evaluate(all_models=False):
    from src.training.evaluate import rollout
    from src.envs.assembly_env import AssemblyEnv
    index=read(RL/'models/model_index.json');rows=[];folder=result_dir('评估')
    for scenario in ['assembly_demo_v1',SCENARIO]:
        env=AssemblyEnv(scenario,root=RL)
        for rule in ['baseline_fixed','baseline_ready_priority']:
            result=rollout(env,rule,202)
            rows.append(dict(scenario=scenario,algorithm=rule,seed=202,checkpoint='NA',checkpoint_steps=0,success=result['success'],model_s=result['modeled_makespan_s'],evidence_level='MODEL_ESTIMATED'))
        env.close()
    candidates=index['runs'] if all_models else [next(r for r in index['runs'] if r['run_id']==index['selected'][a]['run_id']) for a in ['dqn','ppo']]
    for row in candidates:
        for kind in ['best','latest']:
            env,policy,payload,checkpoint=load_policy(row,kind)
            for seed in [202,203,204]:
                result=rollout(env,policy,seed)
                rows.append(dict(scenario=row['scenario'],algorithm=row['algorithm'],seed=row['seed'],evaluation_seed=seed,run_id=row['run_id'],checkpoint_kind=kind,checkpoint=checkpoint.relative_to(ROOT).as_posix(),checkpoint_steps=payload['global_steps'],success=result['success'],model_s=result['modeled_makespan_s'],placements=len(env.state.completed_placements),screws=len(env.state.completed_screws),clamps=len(env.state.completed_internal_clamps),inventory=sum(env.state.inventory.values()),invalid_actions=result['invalid_actions'],safety_rejections=result['safety_rejections'],evidence_level='MODEL_ESTIMATED'))
            env.close()
        print('已评估',row['algorithm'],row['scenario'],'seed',row['seed'],flush=True)
    csvout(folder/'model_evaluation.csv',rows);write(folder/'summary.json',{'status':'PASS' if all(r['success'] for r in rows) else 'FAIL','rows':len(rows),'folder':str(folder)})
    if not all(r['success'] for r in rows):raise RuntimeError('存在未完成装配的模型')
    print('评估结果：',folder);return folder,rows
def chosen(algo):
    index=read(RL/'models/model_index.json');selection=index['selected'][algo]
    return next(r for r in index['runs'] if r['run_id']==selection['run_id']),selection['kind']
def play(algo='ppo'):
    robodk_executable(True)
    from src.training.evaluate import rollout
    row,kind=chosen(algo);env,policy,payload,checkpoint=load_policy(row,kind)
    result=rollout(env,policy,202);events=list(env.action_events);env.close()
    if not result['success']:raise RuntimeError('模型未完成装配，禁止回放')
    folder=result_dir('播放_'+algo);result['policy_source']={'algorithm':algo,'seed':row['seed'],'checkpoint_steps':payload['global_steps'],'checkpoint':checkpoint.relative_to(ROOT).as_posix(),'sha256':digest(checkpoint)}
    write(folder/'policy.json',{'result':result,'events':events})
    write(DEMO/'data/session_root.json',{'result_folder':str(folder)})
    from src.demo_v2.playback import play as execute
    print('正在打开 RoboDK，播放已训练模型的装配动画。',flush=True)
    for attempt in range(2):
        try:
            value=execute(RL,events,result,5,'delivery_'+algo);break
        except ConnectionResetError:
            (folder/f'connection_attempt_{attempt+1}.txt').write_text(traceback.format_exc(),encoding='utf8')
            if attempt:raise
    write(folder/'replay_result.json',value)
    if value['status']!='ANIMATION_READY' or not value['reset_passed']:raise RuntimeError('装配动画或复位失败')
    print('完整装配动画和复位已完成。结果：',folder)
    return folder,value
def clone_run(algo):
    row,_=chosen(algo);origin=RL/'runs/assembly'/row['run_id']
    name='delivery_resume_'+algo+'_'+datetime.now().strftime('%Y%m%dT%H%M%S')+'_'+uuid.uuid4().hex[:6]
    dest=RL/'runs/assembly'/name;(dest/'checkpoints').mkdir(parents=True)
    for kind in ['best','latest']:shutil.copy2(origin/'checkpoints'/(kind+'.pt'),dest/'checkpoints'/(kind+'.pt'))
    meta=read(origin/'run.json');meta.update(run_id=name,sessions=[],delivery_source_run=row['run_id']);write(dest/'run.json',meta)
    return name,dest
def train_or_resume(algo,minutes,steps=None,resume=False):
    from src.training.train import train,resume as resume_run
    if resume:
        name,_=clone_run(algo);return resume_run(RL,name,minutes=minutes,max_steps=steps)
    return train(RL,algo,scenario=SCENARIO,minutes=minutes,seed=7,max_steps=steps)
def short_training_check():
    import torch
    from src.training.train import train,resume
    from src.training.checkpointing import load_checkpoint
    from src.agents.maskable_ppo import SessionMaskablePPO
    def weights(payload,algo):
        if algo=='dqn':return payload['agent']['online']
        return SessionMaskablePPO.load(io.BytesIO(payload['model_zip']),device='cpu').policy.state_dict()
    rows=[];folder=result_dir('短训练验收')
    for algo in ['dqn','ppo']:
        before=set((RL/'runs/assembly').iterdir());train(RL,algo,scenario=SCENARIO,minutes=1,seed=202,max_steps=256)
        created=list(set((RL/'runs/assembly').iterdir())-before)
        if len(created)!=1:raise RuntimeError('不能唯一识别短训练结果')
        p=load_checkpoint(created[0]/'checkpoints/latest.pt')
        rows.append({'algorithm':algo,'test':'fresh_256_steps','steps_after':p['global_steps'],'status':'PASS' if p['global_steps']>=256 else 'FAIL'})
        name,dest=clone_run(algo);before=load_checkpoint(dest/'checkpoints/latest.pt');wa=weights(before,algo)
        resume(RL,name,minutes=1,max_steps=64 if algo=='dqn' else 256)
        after=load_checkpoint(dest/'checkpoints/latest.pt');wb=weights(after,algo)
        delta=max(float(torch.max(torch.abs(wa[k]-wb[k]))) for k in wa if wa[k].is_floating_point())
        record={'algorithm':algo,'test':'resume_delivered_final_checkpoint','steps_before':before['global_steps'],'steps_after':after['global_steps'],'max_parameter_delta':delta,'rng_present':'rng' in before,'status':'PASS' if delta>0 and after['global_steps']>before['global_steps'] else 'FAIL'}
        if algo=='dqn':record.update(replay_buffer_before=len(before['agent']['replay_buffer']),optimizer_before=bool(before['agent']['optimizer']['state']),target_present=bool(before['agent']['target']),epsilon_before=before['agent']['epsilon'])
        else:
            import zipfile
            with zipfile.ZipFile(io.BytesIO(before['model_zip'])) as z:record['optimizer_present']='policy.optimizer.pth' in z.namelist()
        rows.append(record)
    csvout(folder/'training_resume_checks.csv',rows)
    if any(r['status']!='PASS' for r in rows):raise RuntimeError('短训练或续训检查失败')
    return folder,rows
def static_check():
    robodk_executable(True)
    from src.demo_v2.common import prepare
    from src.demo_v2.planner import apply_demo_layout,ROBOT_NAMES,TOOLS
    from src.demo_v2.trajectory import NumericalRobot,pose_error
    from src.demo_v2.path_profile import make_profile
    from src.assembly.first_feed import copied_helpers
    import numpy as np
    folder=result_dir('场景与生成器验收');b=prepare();rows=[]
    with b.ownership():
        for attempt in range(2):
            try:b.connect();reset=b.reset();break
            except ConnectionResetError:
                if attempt:raise
        try:
            r=b.link;version=r.Version();items={x.Name():x for x in r.ItemList()};apply_demo_layout(r)
            for role,name in ROBOT_NAMES.items():
                rb=items[name];rb.setPoseTool(items[TOOLS[role]]);nr=NumericalRobot(rb);q=rb.Joints().list();target=nr.fk(q);solved=nr.solve(target,q);mm,deg=pose_error(target,nr.fk(solved));rows.append({'kind':'robot_kinematics','name':name,'position_error_mm':mm,'orientation_error_deg':deg,'status':'PASS' if mm<=1 and deg<=1 else 'FAIL'})
            with copied_helpers(b) as (c,v,s):
                stock=c.read('External_Screw_Inventory.json');tracks=c.read('Screw_Infeed_Configuration.json')['tracks']
                for screw in stock:
                    obj=items.get(screw['rdk_name']);rows.append({'kind':'screw_inventory','name':screw['rdk_name'],'status':'PASS' if obj and obj.Valid() else 'FAIL'})
                for track in tracks:rows.append({'kind':'feed_track','name':track['axis'],'stock_count':len(track['screws']),'status':'PASS' if items[track['axis']].Valid() else 'FAIL'})
                conveyors=[x for x in items if x.startswith('Conveyor') and items[x].Type()==2]
                if len(stock)!=32:raise RuntimeError('螺钉数量不是32')
                if len(conveyors)!=3:raise RuntimeError('输送带数量不是3：'+str(conveyors))
                rows += [{'kind':'conveyor','name':n,'status':'PASS'} for n in conveyors]
            cache=read(DEMO/'data/trajectory_cache.json')
            op=next(o for a in cache['actions'].values() for o in a['ops'] if o.get('time_profile') and o.get('tcp_samples'))
            profile=make_profile(op['qs'],op['tcp_samples'],op.get('approach',False),op.get('spindle_turns',0));delta=abs(profile['times'][-1]-op['duration_s'])
            rows.append({'kind':'trajectory_generator','name':op['label'],'duration_difference_s':delta,'status':'PASS' if delta<1e-6 else 'FAIL'})
            # Inspect any embedded Python macro references; never run legacy macros.
            macro=[]
            for obj in r.ItemList(10):
                code=obj.setParam('Code')
                macro.append({'name':obj.Name(),'code':code,'disabled_legacy_entry':"raise RuntimeError('Historical entry point is archived." in code})
            write(folder/'embedded_programs.json',macro)
            if not all(m['disabled_legacy_entry'] for m in macro):raise RuntimeError('发现需人工检查的嵌入式宏')
            r.Save(str(folder/'Generated_Layout.rdk'))
            # The exact Rev2 open-bottom H4 geometry is generated from its source
            # dimensions using the retained box-mesh/shape generator, then reset.
            with copied_helpers(b) as (c,v,s):
                rail_vertices=np.vstack([c.box_mesh([18,490,40],[x,0,-20]) for x in (-12,12)])
                rail=c.shape(r,'Delivery_Generator_H4_Sample',rail_vertices,color=(.94,.68,.25,1))
                bounds=rail.setParam('BoundingBox');r.Save(str(folder/'Generated_H4_Rail.stl'),rail)
                if not (folder/'Generated_H4_Rail.stl').is_file():raise RuntimeError('生成的 H4 料槽未能导出')
                np.save(folder/'Generated_H4_Rail.npy',rail_vertices,allow_pickle=False)
                rows.append({'kind':'screwfeed_geometry_generator','name':'Rev2 H4 open-bottom 6mm slot','status':'PASS' if np.allclose(bounds['size'],[42,490,40],atol=.01) else 'FAIL'})
                rail.Delete()
            r.ShowRoboDK();r.Render(True);r.Update();r.Command('Snapshot',str(folder/'station.png'))
            again=b.reset();write(folder/'reset.json',again)
            write(folder/'scene_summary.json',{'RoboDK_version':version,'screws':len(stock),'conveyors':conveyors,'feed_tracks':len(tracks),'robots':ROBOT_NAMES,'scope':'Scene generation/layout, numerical IK, cached trajectory parameter generator, stock and reset; no physical validation'})
        finally:b.disconnect()
    csvout(folder/'scene_checks.csv',rows)
    if any(row['status']!='PASS' for row in rows):raise RuntimeError('场景/生成器验收未全部通过')
    return folder,rows
def main():
    p=argparse.ArgumentParser();p.add_argument('command',choices=['configure','station','play','evaluate','validate','resume','train','baseline','generator-check']);p.add_argument('--algo',choices=['dqn','ppo'],default='ppo');p.add_argument('--minutes',type=float,default=15);p.add_argument('--steps',type=int);p.add_argument('--all-models',action='store_true');p.add_argument('--short-train',action='store_true');p.add_argument('--animate',action='store_true');p.add_argument('--robodk')
    a=p.parse_args()
    try:
        if sys.version_info[:2]!=(3,10):raise RuntimeError('此交付包的 PPO 检查点要求 Python 3.10.x，推荐原训练版本 3.10.10。请按 Environment/installation_guide.md 建立环境。')
        if a.robodk:os.environ['IAR_ROBODK_EXE']=a.robodk
        exe=configure()
        if a.command=='configure':
            if not exe:exe=input('请输入 RoboDK.exe 完整路径：').strip().strip('"')
            if not Path(exe).is_file():raise FileNotFoundError(exe)
            write(ROOT/'Environment/local_settings.json',{'robodk_executable':exe});configure();print('环境设置完成。')
        elif a.command=='station':
            exe=robodk_executable(True);subprocess.Popen([exe,'-NEWINSTANCE','-PORT=20529',str(ROOT/'RoboDK/Final_Workstation.rdk')]);print('已打开最终工作站。')
        elif a.command=='play':play(a.algo)
        elif a.command=='evaluate':evaluate(a.all_models)
        elif a.command=='baseline':
            from src.training.evaluate import rollout
            from src.envs.assembly_env import AssemblyEnv
            env=AssemblyEnv(SCENARIO,root=RL);result=rollout(env,'baseline_fixed',202);folder=result_dir('规则基准');write(folder/'result.json',result);csvout(folder/'timeline.csv',list(env.action_events));env.close();print(result)
        elif a.command in ['resume','train']:train_or_resume(a.algo,a.minutes,a.steps,a.command=='resume')
        elif a.command=='generator-check':static_check()
        elif a.command=='validate':
            folder=result_dir('部署验收');evaluations,rows=evaluate(a.all_models);scene,_=static_check();result={'model_evaluation':str(evaluations),'scene':str(scene),'status':'PASS'}
            if a.short_train:result['short_training']=str(short_training_check()[0])
            if a.animate:result['animation']=str(play(a.algo)[0])
            write(folder/'validation_result.json',result);print('部署验收通过：',folder)
        return 0
    except Exception as ex:
        folder=result_dir('失败记录');(folder/'error.txt').write_text(traceback.format_exc(),encoding='utf8');print('未完成：',ex,'\n日志：',folder,file=sys.stderr);return 2
if __name__=='__main__':raise SystemExit(main())
