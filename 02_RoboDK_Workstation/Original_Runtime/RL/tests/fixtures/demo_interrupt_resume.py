"""Actual SIGINT on the product model, optimizer updates, save and resume.

The signal is raised only inside this process. It is not a physical keyboard
test and cannot send Ctrl+C to an unrelated desktop application.
"""
from pathlib import Path
import hashlib,io,json,signal,sys
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
import torch
from src.agents.masked_dqn import MaskedDQN
from src.agents.maskable_ppo import SessionMaskablePPO
from src.training.train import train,resume
from src.training.checkpointing import find_run
from src.demo.common import result_folder,save

algo=sys.argv[1];folder=result_folder('验收_'+algo.upper())
cls=MaskedDQN if algo=='dqn' else SessionMaskablePPO
method='update' if algo=='dqn' else 'train';original=getattr(cls,method);calls=0
def interrupted(self):
    global calls
    value=original(self);calls+=1
    if calls==(8 if algo=='dqn' else 1):signal.raise_signal(signal.SIGINT)
    return value

def weights(payload):
    if algo=='dqn':state=payload['agent']['online']
    else:state=SessionMaskablePPO.load(io.BytesIO(payload['model_zip']),device='cpu').policy.state_dict()
    digest=hashlib.sha256()
    for k,v in sorted(state.items()):digest.update(k.encode());digest.update(v.cpu().numpy().tobytes())
    return digest.hexdigest()

setattr(cls,method,interrupted)
try:first=train(ROOT,algo,'assembly_demo_v1',minutes=.5,max_steps=2048)
finally:setattr(cls,method,original)
assert first['last_session']['stop_reason']=='user_interrupt'
directory=find_run(ROOT,first['run_id'])
payload=torch.load(directory/'checkpoints/latest.pt',map_location='cpu',weights_only=False)
before=weights(payload);steps=payload['global_steps'];updates=first['gradient_updates']
assert updates>0
second=resume(ROOT,first['run_id'],minutes=.5,max_steps=512)
payload2=torch.load(directory/'checkpoints/latest.pt',map_location='cpu',weights_only=False)
after=weights(payload2)
assert payload2['global_steps']>steps and second['gradient_updates']>updates and after!=before
assert first['result_folder']!=second['result_folder']
required=['本次总结.txt','episodes.csv','evaluations.csv','comparisons.csv','action_timeline.csv','duration_model.csv','session.csv','模型位置.txt','动画证据路径.txt']
for result in [first,second]:
    for name in required:assert (Path(result['result_folder'])/name).is_file(),name
    assert (Path(result['result_folder'])/'配置快照/assembly_demo_v1.yaml').is_file()
report={'passed':True,'test':'product_model_SIGINT_save_resume','algorithm':algo,'run_id':first['run_id'],
    'steps_before_resume':steps,'steps_after_resume':payload2['global_steps'],'optimizer_updates_before_resume':updates,
    'optimizer_updates_after_resume':second['gradient_updates'],'weights_before_resume_sha256':before,'weights_after_resume_sha256':after,
    'interrupted_session':first['last_session'],'resumed_session':second['last_session'],
    'session_folders':[first['result_folder'],second['result_folder']],
    'same_hashes':payload['hashes']==payload2['hashes'],'evidence':'ASSEMBLY_DEMO / MODEL_ESTIMATED',
    'limitation':'Real process SIGINT; not physical keyboard automation'}
assert report['same_hashes']
save(folder/'acceptance.json',report)
save(ROOT/'working_stations/assembly_demo_v1'/('latest_'+algo+'_acceptance.json'),{'folder':str(folder),'run_id':first['run_id']})
print(json.dumps(report,ensure_ascii=False,indent=2))
