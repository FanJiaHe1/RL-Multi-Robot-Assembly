from pathlib import Path
from datetime import datetime
import csv, hashlib, importlib.util, json, shutil, sys
import numpy as np
from robodk.robolink import *
from robodk.robomath import *
from src.backends.robodk_backend import RoboDKExecutionBackend, atomic_json, sha256

ROOT = Path(__file__).resolve().parents[2]
DEMO = ROOT/'working_stations'/'assembly_demo_v2_900s'
REV3 = ROOT/'working_stations'/'ra3_rev3'

def geometry_code_hashes():
    return {name:sha256(ROOT/'src/demo_v2'/name) for name in ['concept_tool.py','positioner.py','fixture_clamp.py','trajectory.py','path_profile.py']}

def read(p):
    return json.loads(Path(p).read_text(encoding='utf-8-sig'))

def save(p, value):
    atomic_json(p, value)

def csv_write(p, rows, fields=None):
    p=Path(p); p.parent.mkdir(parents=True,exist_ok=True)
    fields=fields or list(dict.fromkeys(k for row in rows for k in row))
    with p.open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=fields,extrasaction='ignore');w.writeheader()
        for row in rows:
            w.writerow({k:'NA' if row.get(k) is None else json.dumps(row[k],ensure_ascii=False) if isinstance(row[k],(dict,list,tuple)) else row[k] for k in fields})

def prepare():
    DEMO.mkdir(parents=True,exist_ok=True)
    if not (DEMO/'source').exists():
        shutil.copytree(REV3/'source',DEMO/'source')
    (DEMO/'config').mkdir(exist_ok=True)
    (DEMO/'data').mkdir(exist_ok=True)
    (DEMO/'evidence').mkdir(exist_ok=True)
    config=DEMO/'config'/'paths.yaml'
    if not config.exists():
        config.write_text('project_root: .\nsource_root: source\nrobodk_host: 127.0.0.1\nrobodk_port: 20508\noffline_only: true\nrobodk_executable: \"\"\n',encoding='utf-8')
    if not (DEMO/'preserved_inputs.json').exists():
        paths=[ROOT/'main.py',ROOT/'README_CN.md',ROOT/'README.md',*sorted((ROOT/'src').rglob('*.py'))]
        paths=[p for p in paths if 'demo' not in p.parts]
        backup=DEMO/'source_backup'
        for p in paths:
            q=backup/p.relative_to(ROOT);q.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,q)
        original=read(REV3/'version_manifest.json')['preserved_inputs']
        original[str(REV3/'working_stations/immutable/Group14_3Robot_Repaired.rdk')]=sha256(REV3/'working_stations/immutable/Group14_3Robot_Repaired.rdk')
        save(DEMO/'preserved_inputs.json',original)
    b=RoboDKExecutionBackend(DEMO)
    with b.ownership():b.prepare()
    return b

def module(name,path):
    spec=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);return m

def pose_error(a,b):
    aa=np.array(a.rows if hasattr(a,'rows') else a);bb=np.array(b.rows if hasattr(b,'rows') else b)
    return float(np.linalg.norm(aa[:3,3]-bb[:3,3])),float(np.degrees(np.arccos(np.clip((np.trace(aa[:3,:3].T@bb[:3,:3])-1)/2,-1,1))))

def result_folder(algorithm):
    from uuid import uuid4
    p=Path(read(DEMO/'data/session_root.json')['result_folder'])/'动画证据'/(datetime.now().strftime('%Y-%m-%d_%H-%M-%S')+'_'+algorithm+'_'+uuid4().hex[:8])
    p.mkdir(parents=True);(p/'evidence').mkdir();return p
