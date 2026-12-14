"""Regenerate V2 from preserved V1 geometry in a NEW, unaccepted development copy.

Does not optimize or retrain the released model. Running this entry point is an
explicit request to reproduce the historical geometry/timing build pipeline.
"""
from pathlib import Path
import json,os,shutil,subprocess,sys,datetime
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'Environment'))
import portable
def main():
    if sys.version_info[:2]!=(3,10):raise RuntimeError('Use Python 3.10')
    portable.configure();exe=portable.robodk_executable(True)
    base=ROOT/'Generators'/'Generated'/datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    r=base/'RL';r.mkdir(parents=True,exist_ok=False)
    ignore=shutil.ignore_patterns('__pycache__','.cache','*.pyc','owner.json','active_child.json','executor.lock')
    for name in ['src','config','tests/fixtures','working_stations/ra3_rev3/model_reference']:
        shutil.copytree(ROOT/'RL'/name,r/name,ignore=ignore)
    for name in ['phase3_common.py']:
        shutil.copy2(ROOT/'RL/working_stations/ra3_rev3'/name,r/'working_stations/ra3_rev3'/name)
    demo=r/'working_stations/assembly_demo_v2_900s';demo.mkdir(parents=True)
    for name in ['source','config','data','working_stations/immutable','working_stations/replay']:
        shutil.copytree(ROOT/'RL/working_stations/assembly_demo_v2_900s'/name,demo/name,ignore=ignore)
    # Explicitly unaccepted new version. No released frozen_manifest is copied.
    protected=[ROOT/'RL/config/assembly_demo_v2_900s.yaml',ROOT/'RL/working_stations/assembly_demo_v2_900s/frozen_manifest.json',ROOT/'RL/working_stations/assembly_demo_v2_900s/data/trajectory_cache.json']
    portable.write(demo/'preserved_inputs.json',{os.path.relpath(p,r):portable.digest(p) for p in protected})
    result=base/'Results';(result/'engineering').mkdir(parents=True)
    portable.write(demo/'data/session_root.json',{'result_folder':str(result)})
    import yaml
    config=demo/'config/paths.yaml';settings=yaml.safe_load(config.read_text(encoding='utf8'));settings.update(robodk_executable=exe,robodk_port=20538);config.write_text(yaml.safe_dump(settings),encoding='utf8')
    for p in demo.rglob('Environment/local_settings.json'):
        settings=portable.read(p);settings.update(robodk_exe=exe,python_exe=sys.executable,api_port=20538);portable.write(p,settings)
    env=dict(os.environ,PYTHONPATH=str(r),PYTHONDONTWRITEBYTECODE='1',PYTHONUTF8='1')
    for module in ['engineering','retime_continuous','shorten_approaches','build_scenario']:
        command=[sys.executable,'-m','src.demo_v2.'+module]
        with (result/(module+'.log')).open('wb') as log:
            completed=subprocess.run(command,cwd=r,env=env,stdout=log,stderr=subprocess.STDOUT)
        if completed.returncode:raise RuntimeError(module+' failed; see '+str(result/(module+'.log')))
    portable.write(result/'generation_status.json',{'status':'GENERATED_NOT_ACCEPTED','requires':'Independent full replay, collision/state/reset acceptance and new manifest before any training','released_checkpoint_resume_allowed':False})
    print('Generated new development copy:',base)
if __name__=='__main__':main()
