"""Pin this scenario's source, geometry and learning settings across sessions."""
from pathlib import Path
import hashlib,json

SCENARIO='assembly_demo_v2_900s'
def digest(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()
def manifest_path(root):return Path(root)/'working_stations'/SCENARIO/'frozen_manifest.json'
def verify(root,required=True):
    root=Path(root);p=manifest_path(root)
    if not p.exists():
        if required:raise RuntimeError('V2 has not been frozen and accepted for training')
        return None
    data=json.loads(p.read_text(encoding='utf-8'))
    changed=[name for name,value in data['files'].items() if not (root/name).is_file() or digest(root/name)!=value]
    if changed:raise RuntimeError('Frozen V2 changed; refuse resume: '+', '.join(changed[:8]))
    return data
def scenario_path(root):
    root=Path(root);p=manifest_path(root)
    if p.exists():
        data=json.loads(p.read_text(encoding='utf-8'));name='config/'+SCENARIO+'.yaml'
        if digest(root/name)!=data['files'][name]:raise RuntimeError('Frozen scenario YAML changed')
        return root/data['snapshot_directory']/(SCENARIO+'.yaml')
    return root/'config'/(SCENARIO+'.yaml')
def config_path(root,name,scenario=None):
    root=Path(root)
    if scenario!=SCENARIO:return root/'config'/name
    p=manifest_path(root)
    if p.exists():
        data=json.loads(p.read_text(encoding='utf-8'));return root/data['snapshot_directory']/name
    return root/'config'/SCENARIO/name
