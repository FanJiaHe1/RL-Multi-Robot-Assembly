"""Phase 3 isolated offline validation support. No real robot connection."""
from pathlib import Path
from datetime import datetime,timezone,timedelta
import csv,json,hashlib,shutil,sys
import numpy as np
ROOT=Path(__file__).resolve().parent
RL=ROOT.parents[1]
sys.path.insert(0,str(RL))
from src.backends.robodk_backend import RoboDKExecutionBackend,atomic_json,sha256,compare_snapshots,DispatchRejected
from src.assembly.first_feed import copied_helpers,run_first_feed
from src.assembly.motion_trace import motion_trace
from robodk.robolink import *
from robodk.robomath import *

def read(p):return json.loads(Path(p).read_text(encoding='utf-8-sig'))
def save(p,d):atomic_json(p,d)
def csv_write(p,rows,fields=None):
    if fields is None:fields=list(dict.fromkeys(k for row in rows for k in row))
    with Path(p).open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=fields);w.writeheader()
        for row in rows:w.writerow({k:'NA' if row.get(k) is None else json.dumps(row[k],ensure_ascii=False) if isinstance(row[k],(dict,list,tuple)) else row[k] for k in fields})

def new_session():
    stamp=datetime.now(timezone(timedelta(hours=8))).strftime('%Y%m%d_%H%M%S_%f')
    p=RL/'验证结果'/('RA3_M1_'+stamp);p.mkdir(parents=True);(p/'evidence').mkdir()
    save(ROOT/'latest_validation.json',{'folder':str(p)})
    return p

def connect_reset(b,folder):
    retries=[]
    for attempt in range(3):
        try:
            b.connect();state=b.reset()['snapshot']
            save(folder/'connection_attempts.json',{'connected':True,'retries':retries,'version':b.link.Version(),'port':b.PORT})
            return state
        except (OSError,ConnectionError) as e:
            retries.append({'attempt':attempt+1,'error':repr(e),'scope':'Startup/reset before any commanded robot motion'})
            try:b.disconnect()
            except Exception:b.link=None
    save(folder/'connection_attempts.json',{'connected':False,'retries':retries})
    raise ConnectionError('Owned simulator failed three startup/reset attempts')

def setup(folder):
    if (ROOT/'source/Project/integrated_repair/Group14_3Robot_Repaired.rdk').exists():
        b=RoboDKExecutionBackend(ROOT)
        with b.ownership():b.prepare()
        manifest=read(ROOT/'version_manifest.json')
        save(folder/'input_version_manifest.json',manifest)
        if not all(assert_protected().values()):raise DispatchRejected('Preserved input hash changed')
        return manifest
    candidates=[]
    for candidate in (RL/'working_stations').glob('*/runtime'):
        pins_path=candidate/'data/reset_executor_integrity.json'
        station=candidate/'working_stations/immutable/Group14_3Robot_Repaired.rdk'
        project=candidate/'working_stations/replay/Project/integrated_repair'
        contract=project/'data/Rev2_Runtime_Import.json'
        proof=candidate.parent/'Rev2_Reset_Validation.json'
        if not all(p.exists() for p in [pins_path,station,contract,proof]):continue
        pins=read(pins_path);bad=[]
        if sha256(station)!=pins['scene_sha256']:bad.append('station hash')
        for name,h in pins['protected_files'].items():
            if not (project/name).exists() or sha256(project/name)!=h:bad.append(name)
        if read(contract).get('external_screw_count')!=32 or read(proof).get('status')!='PASS':bad.append('32 screw/reset proof')
        pointer=project/'data/screw_fastening_latest.json'
        last=Path(read(pointer)['result_folder']) if pointer.exists() else None
        if last and not read(last/'test_summary.json').get('reset',{}).get('status')=='PASS':bad.append('last reset')
        candidates.append({'root':str(candidate),'station':str(station),'project':str(project),
            'latest_session':str(last) if last else None,'valid':not bad,'errors':bad,
            'proof_time':max(proof.stat().st_mtime,(last/'test_summary.json').stat().st_mtime if last else 0),
            'scene_sha256':pins['scene_sha256']})
    save(folder/'input_discovery.json',candidates)
    valid=sorted([x for x in candidates if x['valid']],key=lambda x:x['proof_time'])
    if not valid:raise RuntimeError('No integrity-checked 32-screw prior runtime')
    chosen=valid[-1];src=ROOT/'source/Project/integrated_repair';prior=Path(chosen['project'])
    for sub,ext in [('scripts','.py'),('config','.yaml'),('data','.json')]:
        (src/sub).mkdir(parents=True,exist_ok=True)
        for p in (prior/sub).glob('*'+ext):shutil.copy2(p,src/sub/p.name)
    shutil.copy2(chosen['station'],src/'Group14_3Robot_Repaired.rdk')
    save(src/'data/Validated_Paths.json',{})
    env=ROOT/'source/Environment';env.mkdir(parents=True,exist_ok=True)
    for n in ['portable_config.py','local_settings.json']:
        shutil.copy2(Path(chosen['root'])/'working_stations/replay/Environment'/n,env/n)
    (ROOT/'config').mkdir(exist_ok=True);(ROOT/'data').mkdir(exist_ok=True)
    (ROOT/'config/paths.yaml').write_text('project_root: .\nsource_root: source\nrobodk_host: 127.0.0.1\nrobodk_port: 20506\noffline_only: true\nrobodk_executable: \"\"\n',encoding='utf-8')
    originals=[RL.parent/'SB_IAR_ScrewFeed/Project/integrated_repair/Group14_3Robot_Repaired.rdk',
        RL/'working_stations/immutable/Group14_3Robot_Repaired.rdk',RL/'config/actions.yaml',RL/'config/tasks.yaml',
        RL/'data/M5_M6_Interface_Decision.json',RL/'Test_RA3_Rev2.cmd']
    originals += [RL.parent/'SB_IAR_ScrewFeed/Project/integrated_repair/scripts'/n for n in ['robot_controller.py','screw_tool_controller.py']]
    package=RL.parent/'Assembly_Logic_Handover_20261115_Rev2'
    originals += [package/n for n in ['Package_Manifest.json','Screw_Map.json','Geometry_Import_Manifest.json']]
    manifest={'selected_input':chosen,'preserved_inputs':{str(p):sha256(p) for p in originals},
        'source_selection':'Newest successful reset evidence AND matching scene/helper hashes, not directory name',
        'original_station_modified':False,'training_started':False,'physical_robot_connected':False}
    save(ROOT/'version_manifest.json',manifest);save(folder/'input_version_manifest.json',manifest)
    return manifest

def pose_error(a,b):
    aa=np.array(a.rows if hasattr(a,'rows') else a);bb=np.array(b.rows if hasattr(b,'rows') else b)
    pos=float(np.linalg.norm(aa[:3,3]-bb[:3,3]));cs=float(np.clip((np.trace(aa[:3,:3].T@bb[:3,:3])-1)/2,-1,1))
    return pos,float(np.degrees(np.arccos(cs)))

class FKVerifiedIK:
    """Numerical inverse of the unchanged RoboDK FK; joint limits are mandatory."""
    def __init__(self,robot):
        self.robot=robot;lo,hi,_=robot.JointLimits();self.lo=np.array(lo.list());self.hi=np.array(hi.list())
    def solve_flange(self,target,seed):
        if len(seed)!=6:raise DispatchRejected('IK seed must contain six real robot joints')
        desired=np.array(target.rows)
        def residual(q):
            actual=np.array(self.robot.SolveFK(q.tolist()).rows)
            rotation=desired[:3,:3].T@actual[:3,:3]
            theta=np.arccos(np.clip((np.trace(rotation)-1)/2,-1,1))
            vector=np.array([rotation[2,1]-rotation[1,2],rotation[0,2]-rotation[2,0],rotation[1,0]-rotation[0,1]])
            if theta<1e-7:angular=.5*vector
            elif abs(np.pi-theta)<1e-5:
                eigenvalues,eigenvectors=np.linalg.eigh((rotation+rotation.T)/2)
                axis=eigenvectors[:,np.argmax(eigenvalues)]
                if np.dot(axis,vector)<0:axis=-axis
                angular=theta*axis
            else:angular=theta*vector/(2*np.sin(theta))
            return np.r_[actual[:3,3]-desired[:3,3],100*angular]
        q=np.clip(np.asarray(seed,dtype=float)[:6],self.lo+1e-7,self.hi-1e-7);damping=.001;calls=0
        for iteration in range(150):
            value=residual(q);calls+=1
            if np.linalg.norm(value[:3])<1e-5 and np.linalg.norm(value[3:])<1e-5:break
            jac=np.zeros((6,6));epsilon=.001
            for i in range(6):
                trial=q.copy();step=epsilon if q[i]+epsilon<=self.hi[i] else -epsilon
                trial[i]+=step;jac[:,i]=(residual(trial)-value)/step;calls+=1
            delta=-np.linalg.solve(jac.T@jac+damping*np.eye(6),jac.T@value)
            delta*=min(1,10/max(abs(delta))) if max(abs(delta)) else 1
            improved=False
            for scale in [1,.5,.25,.1,.05]:
                trial=np.clip(q+scale*delta,self.lo,self.hi);rv=residual(trial);calls+=1
                if np.dot(rv,rv)<np.dot(value,value):q=trial;damping=max(1e-8,damping/3);improved=True;break
            if not improved:
                damping*=10
                if damping>1e9:break
        q=q.tolist();error=pose_error(target,self.robot.SolveFK(q))
        if error[0]>.01 or error[1]>.01 or not np.all((np.array(q)>=self.lo)&(np.array(q)<=self.hi)):
            raise DispatchRejected('Numerical IK did not converge within strict limits: '+str(error))
        return q,{'position_error_mm':error[0],'orientation_error_deg':error[1],'function_evaluations':calls,
                  'within_joint_limits':True,'solver':'FK_CONSTRAINED_NUMERICAL_IK','model_changed':False}
    def solve_tcp(self,world,seed):
        rb=self.robot
        return self.solve_flange(invH(rb.PoseAbs())*world*invH(rb.PoseTool()),seed)

def assert_protected():
    m=read(ROOT/'version_manifest.json')
    return {p:sha256(Path(p))==h for p,h in m['preserved_inputs'].items()}

def capture(r,folder,name,target,offset=(180,-220,140)):
    camera=[a+b for a,b in zip(target,offset)];z=[a-b for a,b in zip(camera,target)]
    frames=[x for x in r.ItemList(ITEM_TYPE_FRAME) if x.Visible()];tcp=r.Item('Screwdriver_TCP');visible=tcp.Visible()
    for x in frames:x.setVisible(False)
    tcp.setVisible(False)
    coords=r.Command('ShowCoords');r.Command('ShowCoords','0')
    try:
        r.setViewPose(invH(point_Zaxis_2_pose(camera,z,[0,0,1])));r.Render(True);r.Update()
        p=folder/'evidence'/name;r.Command('Snapshot',str(p))
        if not p.exists():raise RuntimeError('Snapshot missing')
    finally:
        for x in frames:x.setVisible(True)
        tcp.setVisible(visible);r.Command('ShowCoords',coords if coords in ['0','1'] else '1');r.Render(False)

