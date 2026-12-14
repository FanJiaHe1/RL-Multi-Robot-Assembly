"""Create the authorized independent 900 s study without changing v1."""
from pathlib import Path
from datetime import datetime
import hashlib,json,shutil,sys,zipfile
import yaml
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
V1=ROOT/'working_stations/assembly_demo_v1'
V2=ROOT/'working_stations/assembly_demo_v2_900s'
def digest(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def save(p,v):p.parent.mkdir(parents=True,exist_ok=True);p.write_text(json.dumps(v,ensure_ascii=False,indent=2),encoding='utf-8')
if V2.exists():raise SystemExit('V2 already exists; inspect and continue it, never overwrite.')
V2.mkdir(parents=True)
result=ROOT/'训练结果/夜间优化'/datetime.now().strftime('%Y-%m-%d_%H-%M-%S')
result.mkdir(parents=True)
for d in ['配置快照','模型索引','动画证据','engineering','source_before']:(result/d).mkdir()
save(V2/'data/session_root.json',{'result_folder':str(result)})
pins=json.loads((V1/'preserved_inputs.json').read_text(encoding='utf-8'))
for p in [ROOT/'config/assembly_demo_v1.yaml',ROOT/'config/dqn.yaml',ROOT/'config/ppo.yaml',ROOT/'config/evaluation.yaml',V1/'data/trajectory_cache.json',*sorted((ROOT/'src/demo').glob('*.py'))]:pins[str(p)]=digest(p)
save(V2/'preserved_inputs.json',pins);save(result/'配置快照/v1_preserved_hashes.json',pins)
for name in ['assembly_demo_v1.yaml','dqn.yaml','ppo.yaml','evaluation.yaml']:shutil.copy2(ROOT/'config'/name,result/'配置快照'/name)
shutil.copy2(ROOT/'训练结果/装配仿真/本轮研究结论_CN.md',result/'配置快照/v1研究结论_CN.md')
code=ROOT/'src/demo_v2';code.mkdir(exist_ok=True)
for name in ['__init__.py','common.py','parameters.py','trajectory.py','planner.py','concept_tool.py','positioner.py','fixture_clamp.py','playback.py','timing.py']:
    p=ROOT/'src/demo'/name
    text=p.read_text(encoding='utf-8') if p.exists() else ''
    text=text.replace('assembly_demo_v1','assembly_demo_v2_900s').replace('Assembly_Demo_v1','Assembly_Demo_v2_900s').replace("ROOT/'src/demo'","ROOT/'src/demo_v2'").replace('src.demo.','src.demo_v2.')
    text=text.replace('robodk_port: 20507','robodk_port: 20508')
    if name=='parameters.py':text=text.replace('speed_override=.60','speed_override=.70')
    if name=='playback.py':text=text.replace('模型速度60%','模型参考速度70%').replace('rb.setSpeed(180,60,300,180)','rb.setSpeed(210,70,300,180)')
    if name=='common.py':
        text=text.replace("p=ROOT/'训练结果'/'装配仿真'/(datetime.now().strftime('%Y-%m-%d_%H-%M-%S')+'_'+algorithm+'_'+uuid4().hex[:8])", "p=Path(read(DEMO/'data/session_root.json')['result_folder'])/'动画证据'/(datetime.now().strftime('%Y-%m-%d_%H-%M-%S')+'_'+algorithm+'_'+uuid4().hex[:8])")
    (code/name).write_text(text,encoding='utf-8')
shutil.copytree(V1/'source',V2/'source')
(V2/'config').mkdir(exist_ok=True)
(V2/'config/paths.yaml').write_text('project_root: .\nsource_root: source\nrobodk_host: 127.0.0.1\nrobodk_port: 20508\noffline_only: true\nrobodk_executable: \"\"\n',encoding='utf-8')
for name in ['trajectory_cache.json','intended_contacts.json','layout_spec.json','M6_adapter_candidate.json','duration_model.csv','macro_operation_times.csv']:
    shutil.copy2(V1/'data'/name,V2/'data'/name)
shutil.copy2(V1/'data/trajectory_cache.json',V2/'data/v1_original_cache.json')
scenario=yaml.safe_load((ROOT/'config/assembly_demo_v1.yaml').read_text(encoding='utf-8'))
scenario.update(scenario_id='assembly_demo_v2_900s',version='2.0.0-preparing',MODEL_READY=False,ANIMATION_READY=False,blockers=['V2 engineering and replay verification pending'])
scenario['parameters']['speed_override']=.70
scenario['parameters']['source']='70% of the unchanged declared simulation references; not manufacturer-rated maxima'
(ROOT/'config/assembly_demo_v2_900s.yaml').write_text(yaml.safe_dump(scenario,allow_unicode=True,sort_keys=False),encoding='utf-8')
cfg=ROOT/'config/assembly_demo_v2_900s';cfg.mkdir(exist_ok=True)
for name in ['dqn.yaml','ppo.yaml','evaluation.yaml']:shutil.copy2(ROOT/'config'/name,cfg/name)
save(result/'status.json',{'status':'PREPARING','scenario':'assembly_demo_v2_900s','training_started':False,'model_target_s':900,'result_folder':str(result)})
(result.parent/'最近一次结果.txt').write_text(str(result)+'\n状态 PREPARING，训练尚未开始\n',encoding='utf-8')
archive=ROOT/'config_snapshot.zip'
with zipfile.ZipFile(archive) as z:
    check={n:{'archive_sha256':hashlib.sha256(z.read(n)).hexdigest(),'local_sha256':digest(ROOT/'config'/Path(n).name)} for n in z.namelist() if n.endswith('.yaml')}
save(result/'配置快照/uploaded_config_comparison.json',check)
assert all(v['archive_sha256']==v['local_sha256'] for v in check.values())
print(result)
