"""Exercise the launchers' actual main.py menu routes through standard input.

This is a menu/CLI test, not a desktop double-click or keyboard-input claim.
Run only after final scene configuration is frozen; each session is separate.
"""
from pathlib import Path
import json,os,subprocess,sys
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
from src.demo.common import result_folder,save

folder=result_folder('入口菜单验收');records=[]
env=dict(os.environ,PYTHONUTF8='1',PYTHONUNBUFFERED='1',RL_PAUSE_ON_ERROR='0')
for algo in ['dqn','ppo']:
    for title,answers in [('new','1\n0.03\n'),('resume','2\n1\n0.03\n'),('exit','0\n')]:
        command=[sys.executable,'-X','utf8',str(ROOT/'main.py'),'demo','train','--algo',algo,'--interactive']
        run=subprocess.run(command,input=answers,cwd=ROOT,env=env,text=True,encoding='utf-8',stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=90)
        log=folder/(algo+'_'+title+'.log');log.write_text(run.stdout,encoding='utf-8')
        records.append({'algorithm':algo,'choice':title,'returncode':run.returncode,'log':str(log)})
        if run.returncode!=0:
            save(folder/'acceptance.json',{'passed':False,'records':records});raise RuntimeError('Menu failed: '+str(log))
save(folder/'acceptance.json',{'passed':True,'records':records,'limitation':'Standard-input menu execution; no physical double-click or keyboard claim'})
save(ROOT/'working_stations/assembly_demo_v1/latest_menu_acceptance.json',{'folder':str(folder)})
print(json.dumps({'passed':True,'folder':str(folder),'records':records},ensure_ascii=False,indent=2))
