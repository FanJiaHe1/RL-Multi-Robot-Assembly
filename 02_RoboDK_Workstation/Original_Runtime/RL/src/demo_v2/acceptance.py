"""Pre-training model comparison, provenance, full animation and frozen inputs."""
from .common import *
from .parameters import parameter_hash
import yaml,copy,itertools

def analyze():
    from src.envs.assembly_env import AssemblyEnv
    from src.training.evaluate import rollout
    result=Path(read(DEMO/'data/session_root.json')['result_folder']);env=AssemblyEnv('assembly_demo_v2_900s',root=ROOT)
    rows=[];fixed=None
    for method,seeds in [('baseline_fixed',[101]),('baseline_ready_priority',[101]),('baseline_path_heuristic',[101]),('random_valid',list(range(30)))]:
        for seed in seeds:
            r=rollout(env,method,seed);rows.append({'method':method,'seed':seed,'success':r['success'],'cycle_s':r['modeled_makespan_s'],'screws':len(env.state.completed_screws),'placements':len(env.state.completed_placements),'clamps':len(env.state.completed_internal_clamps),'inventory':env.state.inventory,'invalid_actions':r['invalid_actions']})
            if method=='baseline_fixed':fixed={'result':r,'events':list(env.action_events),'label':method}
    if not all(r['success'] and r['screws']==32 and r['placements']==9 and r['clamps']==4 and sum(r['inventory'].values())==0 for r in rows):raise RuntimeError('Product completeness failed')
    spread=max(r['cycle_s'] for r in rows)-min(r['cycle_s'] for r in rows)
    if spread<=1e-6:raise RuntimeError('No real timing choices; do not train flat scene')
    csv_write(result/'engineering/Rule_and_Random_Comparison.csv',rows);save(result/'baseline_policy.json',fixed);save(result/'best_policy.json',fixed)
    csv_write(result/'最佳动作时间线.csv',fixed['events'])
    cache=read(DEMO/'data/trajectory_cache.json');stages=read(result/'工程阶段.json');stages['V2_Rule_s']=fixed['result']['modeled_makespan_s'];stages['random_spread_s']=spread;save(result/'工程阶段.json',stages)
    changes=read(result/'engineering/Path_Changes.json')
    attribution=[{'stage':'V1','cycle_s':stages['V1_s'],'source':'Preserved accepted v1'}, {'stage':'V2-Speed','cycle_s':stages['V2_Speed_s'],'source':'70% original references; same original route'}, {'stage':'V2-Path','cycle_s':stages['V2_Rule_s'],'source':'Checked shortcuts, tool persistence, short approaches and continuous FK speed profile'}, {'stage':'V2-Policy','cycle_s':None,'source':'Pending actual training; do not attribute engineering gain to RL'}]
    csv_write(result/'工程改进归因.csv',attribution)
    protections=[{'path':p,'expected':h,'actual':sha256(Path(p))} for p,h in read(DEMO/'preserved_inputs.json').items()]
    csv_write(result/'engineering/Protected_Inputs.csv',protections)
    if any(x['expected']!=x['actual'] for x in protections):raise RuntimeError('Protected original or V1 changed')
    speeds=[]
    for name,a in {**cache['actions'],**cache.get('alternatives',{})}.items():
        for index,op in enumerate(a['ops']):
            if op.get('time_profile'):speeds.append({'task':name,'step':index,'label':op['label'],'duration_s':op['duration_s'],**op['time_profile']['audit']})
    csv_write(result/'engineering/Speed_Acceleration_Audit_Final.csv',speeds)
    if any(s['velocity_ratio']>1.001 or s['acceleration_ratio']>1.001 for s in speeds):raise RuntimeError('Motion speed limit exceeded')
    manifest={'schema_hash':env.schema_hash,'config_hash':env.config_hash,'task_graph_hash':env.task_graph_hash,'duration_model_hash':env.duration_model_hash,'tasks':len(env.scenario['tasks']),'actions':len(env.actions),'route_groups':env.scenario['required_action_groups'],'minimum_observed_s':min(r['cycle_s'] for r in rows),'maximum_observed_s':max(r['cycle_s'] for r in rows),'search_scope':'30 random legal routes + 3 competent rules; not an asserted general optimum','removed_intermediate_homes':sum(x.get('change')=='remove_intermediate_home' for x in changes),'unchanged_tool_operations_removed':sum(x.get('change')=='unchanged_tool_mode_held' for x in changes)}
    save(result/'model_acceptance.json',manifest);print(manifest,flush=True);env.close()
    return fixed

def replay():
    from .playback import play
    from .frozen import manifest_path,verify
    frozen=manifest_path(ROOT).exists()
    if frozen:verify(ROOT)
    result=Path(read(DEMO/'data/session_root.json')['result_folder']);policy=read(result/'baseline_policy.json')
    value=play(ROOT,policy['events'],policy['result'],5,'v2_rule_acceptance')
    save(result/'工程动画验收.json',value)
    if value['status']!='ANIMATION_READY' or not value['reset_passed']:raise RuntimeError('Full replay did not pass')
    if frozen:return value
    p=ROOT/'config/assembly_demo_v2_900s.yaml';scene=yaml.safe_load(p.read_text(encoding='utf-8'));scene['ANIMATION_READY']=True
    scene['accepted_animation']=str(Path(value['result_folder'])/'animation_result.json');p.write_text(yaml.safe_dump(scene,allow_unicode=True,sort_keys=False),encoding='utf-8')
    analyze()
    return value

def freeze():
    from .frozen import digest,manifest_path
    result=Path(read(DEMO/'data/session_root.json')['result_folder']);accepted=read(result/'工程动画验收.json')
    if accepted['status']!='ANIMATION_READY' or not accepted['reset_passed']:raise RuntimeError('Cannot freeze without full animation and reset')
    snapshot=result/'配置快照/v2_frozen';snapshot.mkdir(exist_ok=True)
    config=[ROOT/'config/assembly_demo_v2_900s.yaml',*sorted((ROOT/'config/assembly_demo_v2_900s').glob('*.yaml'))]
    for p in config:shutil.copy2(p,snapshot/p.name)
    paths=config+[ROOT/'main.py',ROOT/'overnight_runner.py',*sorted((ROOT/'src').rglob('*.py'))]
    paths+=[DEMO/'data'/n for n in ['trajectory_cache.json','intended_contacts.json','layout_spec.json']]
    paths+=[*snapshot.glob('*.yaml')]
    pins={p.relative_to(ROOT).as_posix():digest(p) for p in paths}
    value={'scenario':'assembly_demo_v2_900s','frozen_at':datetime.now().astimezone().isoformat(),'snapshot_directory':snapshot.relative_to(ROOT).as_posix(),'files':pins,'full_replay':accepted['result_folder']}
    value['manifest_hash']=hashlib.sha256(json.dumps(value,sort_keys=True,ensure_ascii=False).encode()).hexdigest();save(manifest_path(ROOT),value);save(result/'配置快照/frozen_manifest.json',value)
    print('FROZEN',value['manifest_hash'],flush=True)
    return value

if __name__=='__main__':
    import argparse
    p=argparse.ArgumentParser();p.add_argument('operation',choices=['analyze','replay','freeze']);a=p.parse_args();globals()[a.operation]()
