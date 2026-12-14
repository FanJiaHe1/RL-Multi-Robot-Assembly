"""Create a versioned RA3 test input from the pinned scene and Rev2 CAD meshes.

Setup/import and simulator-reset operations are not assembly motions. No source
station, old integrity pin or production action is overwritten.
"""
from __future__ import annotations
from pathlib import Path
import argparse
import copy
import json
import shutil
import sys
import time
import numpy as np

PROJECT = Path(__file__).resolve().parents[1]
RL = Path(__file__).resolve().parents[5]
sys.path.insert(0,str(RL))
from src.backends.robodk_backend import RoboDKExecutionBackend, atomic_json, sha256, compare_snapshots
from src.assembly.first_feed import copied_helpers

PACKAGE = RL.parent/'Assembly_Logic_Handover_20261115_Rev2'
VERSION = RL/'working_stations/ra3_rev2_20261115'
BOOT = VERSION/'bootstrap'
RUNTIME = VERSION/'runtime'
NAMES = {'Base_Plat':'Base Plat','Support_Base':'Support Base','Lead_Screw':'Lead Screw',
 'Lead_Screw_Motor':'Lead Screw Motor','Adapter_Platform':'Adapter Platform',
 'M5_Worm_Shaft_ONLY':'Legacy6_M5_Worm_Shaft_FK10',
 'M6_Motor_Mount_Coupling':'Legacy6_M6_Worm_Motor_Mount_Coupling',
 'Worm_Gear':'Worm Gear','Robotic_Arm_Mounting_Plate':'Robotic Arm Mounting Plate'}

def read(p):return json.loads(Path(p).read_text(encoding='utf-8-sig'))

def profile(root, station, port):
    if (root/'data/reset_executor_integrity.json').exists():
        raise RuntimeError('Version already pinned; reuse its tests or create an explicit new version: '+str(root))
    src=root/'source/Project/integrated_repair'
    for folder,suffix in [('scripts','.py'),('data','.json'),('config','.yaml')]:
        (src/folder).mkdir(parents=True,exist_ok=True)
        for f in (PROJECT/folder).glob('*'+suffix):shutil.copy2(f,src/folder/f.name)
    shutil.copy2(station,src/'Group14_3Robot_Repaired.rdk')
    env=root/'source/Environment';env.mkdir(parents=True,exist_ok=True)
    for n in ['portable_config.py','local_settings.json']:
        shutil.copy2(RL/'working_stations/replay/Environment'/n,env/n)
    (root/'config').mkdir(parents=True,exist_ok=True)
    (root/'data').mkdir(exist_ok=True)
    (root/'config/paths.yaml').write_text(
        'project_root: .\nsource_root: source\nrobodk_host: 127.0.0.1\n'
        f'robodk_port: {port}\noffline_only: true\nrobodk_executable: \"\"\n',encoding='utf-8')
    return src

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--reset-only',action='store_true');args=parser.parse_args()
    VERSION.mkdir(parents=True,exist_ok=True)
    if not args.reset_only:
        baseline=RL/'working_stations/immutable/Group14_3Robot_Repaired.rdk'
        oldpins=read(RL/'data/reset_executor_integrity.json')
        if sha256(baseline)!=oldpins['scene_sha256']:raise RuntimeError('Known baseline integrity failed')
        for name,digest in oldpins['protected_files'].items():
            if sha256(PROJECT/name)!=digest:raise RuntimeError('Known helper integrity failed: '+name)
        manifest={x['path']:x for x in read(PACKAGE/'Package_Manifest.json')}
        geometry=read(PACKAGE/'Geometry_Import_Manifest.json')
        checks={}
        for name in ['Geometry_Import_Manifest.json','Screw_Map.json','Assembly_Process_Map.json','Tool_And_Clamp_Contract.json'] + [
            'Geometry_For_Import/'+a['mesh_file'] for a in geometry['assets']]:
            checks[name]=sha256(PACKAGE/name)
            if checks[name]!=manifest[name]['sha256']:raise RuntimeError('Rev2 asset hash failed: '+name)
        atomic_json(VERSION/'release_input_integrity.json',{'old_baseline':sha256(baseline),'new_files':checks,
            'current_original_source_hash':sha256(RL.parent/'SB_IAR_ScrewFeed/Project/integrated_repair/Group14_3Robot_Repaired.rdk'),
            'original_source_adopted':False,'scope':'Only pinned runtime helpers and 46 release inputs; not a whole-source audit'})
        if not (BOOT/'data/reset_executor_integrity.json').exists():
            profile(BOOT,baseline,20504)
        b=RoboDKExecutionBackend(BOOT)
        with b.ownership():
            print('CONNECTING_BOOTSTRAP',flush=True)
            b.connect();print('CONNECTED_BOOTSTRAP',flush=True);b.reset();print('RESET_BOOTSTRAP',flush=True)
            with copied_helpers(b) as (c,v,scopes):
                r=b.link;assets={a['asset']:a for a in geometry['assets']};imported=[]
                # The existing H4 trough has a solid web 32 mm below the top;
                # M5x40 tips hit it. Open only the 6 mm centre slot through that
                # web. The outside envelope, rail top and stand seat stay fixed.
                old_axis=c.item(r,'Screw_Infeed_H4_Index');old_base=old_axis.Parent()
                axis_pose=old_axis.PoseAbs();base_pose=old_base.PoseAbs();base_parent=old_base.Parent()
                children=list(old_axis.Childs());base_name=old_base.Name()
                old_axis.setName('H4_PRE_REV2_SETUP_ONLY');old_base.setName(base_name+'_PRE_REV2_SETUP_ONLY')
                rail_vertices=np.vstack([c.box_mesh([18,490,40],[x,0,-20]) for x in (-12,12)])
                rail=c.shape(r,'H4_OPEN_BOTTOM_BUILD',rail_vertices,color=(.94,.68,.25,1))
                axis=r.BuildMechanism(c.MAKE_ROBOT_1T,[rail,None],[],[0],[0],[1],[0],[489],
                                      c.rotx(-c.pi/2),c.eye(4),'Screw_Infeed_H4_Index')
                new_base=axis.Parent();new_base.setName(base_name);new_base.setParent(base_parent);new_base.setPoseAbs(base_pose)
                new_base.setVisible(False);axis.setVisible(True,False);axis.setSpeedJoints(30)
                if compare_snapshots(axis.PoseAbs().rows,axis_pose.rows,tolerance=1e-6):raise RuntimeError('H4 replacement changed index frame')
                for child in children:child.setParentStatic(axis)
                old_base.Delete()
                if rail.Valid():rail.Delete()
                print('H4_OPEN_BOTTOM_SLOT: 6mm slot, same top/envelope/stand interface, 489mm axis limit',flush=True)
                def mesh(asset):
                    a=np.load(PACKAGE/'Geometry_For_Import'/assets[asset]['mesh_file'],allow_pickle=False)
                    if a.ndim!=2 or a.shape[1]!=3 or a.shape[0]%3 or not np.isfinite(a).all():
                        raise ValueError('Invalid triangle mesh: '+asset)
                    return a
                def replace(name,vertices,parent=None,world=None,color=None):
                    old=r.Item(name,c.ITEM_TYPE_OBJECT)
                    if old.Valid():
                        parent=old.Parent();local=old.Pose();children=list(old.Childs())
                        old.setName(name+'_PRE_REV2_SETUP_ONLY')
                    else:local=None;children=[]
                    new=r.AddShape(c.Mat(vertices.tolist()).tr())
                    if not new.Valid():raise RuntimeError('RoboDK mesh import failed: '+name)
                    new.setName(name)
                    new.setParent(parent)
                    if world is not None:new.setPoseAbs(world)
                    elif local is not None:new.setPose(local)
                    else:new.setPoseAbs(world)
                    if color:new.setColor(color)
                    for child in children:child.setParentStatic(new)
                    if old.Valid():old.Delete()
                    imported.append({'name':name,'vertices':len(vertices),'parent':new.Parent().Name(),
                                     'local_pose':new.Pose().rows,'world_pose':new.PoseAbs().rows})
                    return new
                for asset,name in NAMES.items():
                    vertices=mesh(asset)
                    if asset=='M5_Worm_Shaft_ONLY':
                        # Explicit user waiver: a compound retains BOTH complete
                        # meshes. Only internal self-fit is not collision-tested.
                        vertices=np.concatenate([vertices,mesh('M5_FK10_Support_ONLY')])
                    replace(name,vertices,color=[.65,.7,.74,1])
                    print('IMPORTED_PART',name,flush=True)
                smap=read(PACKAGE/'Screw_Map.json')
                legacy={x['screw_id']:x for x in c.read('External_Screw_Inventory.json')}
                tracks=c.read('Screw_Infeed_Configuration.json')
                newrows=[]
                external=[x for x in smap['screws'] if x['classification'] in ['INHERITED_EXTERNAL_FASTENING','ADDED_EXTERNAL_FASTENING']]
                def itemname(x):return x.get('rdk_inherited_item_name') or x.get('suggested_new_item_name') or x['copy_instance']
                queues={}
                for tr in tracks['tracks']:
                    previous=tr['screws']
                    lane=[x for x in external if x['tool_hex_mm']==tr['bit_mm']]
                    lane.sort(key=lambda x:(int(x['image_process'][1:]),previous.index(itemname(x)) if itemname(x) in previous else int(x['native_instance'].rsplit('-',1)[1])))
                    queues[tr['bit_mm']]=[itemname(x) for x in lane]
                    tr['screws']=queues[tr['bit_mm']]
                for row in external:
                    sid=row['native_instance'];bit=row['tool_hex_mm'];old=legacy.get(sid)
                    tr=next(x for x in tracks['tracks'] if x['bit_mm']==bit)
                    inv=copy.deepcopy(old) if old else copy.deepcopy(next(x for x in legacy.values() if x['hex_bit_mm']==bit))
                    name=row.get('rdk_inherited_item_name') or row.get('suggested_new_item_name') or row['copy_instance']
                    # Initial stock setup only: M6 follows M3 and precedes M7.
                    # This also keeps 40 mm screws away from the rear crossbar.
                    pose=np.array(inv['inventory_world_pose']);pose[1,3]=-575-tr['pitch_mm']*tr['screws'].index(name)
                    inv['inventory_world_pose']=pose.tolist()
                    transform=np.array(row['native_body_pose_mm']);xyz=mesh('Fastener_ISO_'+sid.rsplit('-',1)[1].zfill(2))
                    # Screw item origin remains the head frame used by pickup.
                    local=(xyz-transform[:3,3])@transform[:3,:3]
                    obj=replace(name,local,c.item(r,tr['axis']),c.Mat(inv['inventory_world_pose']),[.62,.62,.65,1])
                    if compare_snapshots(obj.PoseAbs().rows,inv['inventory_world_pose'],tolerance=.001):
                        raise RuntimeError('Configured inventory placement mismatch: '+name)
                    inv.update(screw_id=sid,rdk_name=name,config=row['native_configuration'],size=row['size'],
                        group=NAMES['M5_Worm_Shaft_ONLY'] if row['image_process']=='M5' else NAMES['M6_Motor_Mount_Coupling'] if row['image_process']=='M6' else inv['group'],
                        task_id=row['image_process'],native_transform=row['native_body_pose_mm'],
                        native_insertion_axis=row['native_insertion_axis'],native_head_top_mm=row['native_head_top_mm'],
                        nominal_pitch_mm=row['pitch_mm'],thread_engagement_mm=row.get('local_geometry_verification',{}).get('thread_engagement_mm'),
                        length_mm=float(row['size'].split('x')[1]),status='REV2_IMPORTED_NOT_PATH_VALIDATED',
                        socket_engagement_status='Existing 1.8mm candidate; new sockets still require trajectory validation')
                    newrows.append(inv)
                for tr in tracks['tracks']:
                    tr['max_travel_mm']=tr['first_index_mm']+(len(tr['screws'])-1)*tr['pitch_mm']
                    axis=c.item(r,tr['axis']);lo,hi,_=axis.JointLimits()
                    if tr['max_travel_mm']>hi.list()[0]:axis.setJointLimits(lo.list(),[tr['max_travel_mm']])
                # Extend the existing approved map. No existing active pair is disabled.
                collision=c.read('Integrated_Collision_Map.json');rows=collision['rows']
                links=[]
                for obj in v.physical_items(r):
                    n=6 if obj.Type()==2 and len(obj.Joints().list())==6 else 6 if obj.Name()=='RA1_RobotiQ_2F85_Mechanism' else 1 if obj.Type()==2 else 0
                    links += [(obj.Name(),i) for i in range(n+1)]
                import itertools
                keys={(a,i,bb,j) for a,bb,i,j,_,_ in rows}
                added=0
                for (a,i),(bb,j) in itertools.combinations(links,2):
                    if (a,i,bb,j) not in keys and (bb,j,a,i) not in keys:
                        rows.append([a,bb,i,j,1,'Rev2 added geometry: collision checks enabled']);added+=1
                collision.update(rows=rows,enabled=sum(x[4] for x in rows),revision='REV2',new_active_pairs=added)
                c.dump('Integrated_Collision_Map.json',collision);v.apply_map(r);r.Update()
                pairs=v.contacts(r);bounds=v.bounds(r,[c.item(r,x['name']) for x in imported])
                atomic_json(VERSION/'import_geometry_checks.json',{'static_collisions':pairs,'workspace_violations':bounds,
                    'new_active_pairs':added,'imported_objects':imported,'external_count':len(newrows),
                    'compound_internal_fit':'FK10 and worm retained in one rigid M5 mesh, per user authorization; all external collision pairs remain checked'})
                if pairs or bounds:raise RuntimeError('Rev2 initial geometry does not pass collision/workspace checks; see import_geometry_checks.json')
                staged=VERSION/'Rev2_Candidate_Initial.rdk';r.Save(str(staged))
                finalsrc=profile(RUNTIME,staged,20505)
                atomic_json(finalsrc/'data/External_Screw_Inventory.json',newrows)
                atomic_json(finalsrc/'data/Screw_Infeed_Configuration.json',tracks)
                atomic_json(finalsrc/'data/Integrated_Collision_Map.json',collision)
                atomic_json(finalsrc/'data/Validated_Paths.json',{})
                contract={'revision':'REV2','geometry_imported':True,'external_screw_count':32,
                    'workpiece_asset_count':10,'runtime_rigid_workpiece_groups':9,'in_place_H2P5_clamps':4,
                    'asset_hashes':checks,'baseline_derivation':sha256(baseline),'full_action_validation':False,
                    'internal_fit_waiver':read(PROJECT/'data/screw_fastening_config.json')['user_authorized_internal_fit_waiver'],
                    'H4_feeder_change':'6mm centre slot opened through the bottom web for M5x40. Outside envelope, top Z800 and stand seating unchanged. Stock queued by process order. Static and moving checks required.',
                    'remaining_gates':['BASE_FIXTURE_CONTACT','M5_LOADED_PATH_GATE','M6_LOADED_PATH_GATE','H2P5_EXCHANGE_AND_CLAMP_GATE','FULL_ASSEMBLY_BASELINE']}
                atomic_json(finalsrc/'data/Rev2_Runtime_Import.json',contract)
                for fn in ['Assembly_Process_Map.json','Tool_And_Clamp_Contract.json']:
                    shutil.copy2(PACKAGE/fn,finalsrc/'data'/('Rev2_'+fn))
                print('REV2_CANDIDATE_SAVED',str(staged),flush=True)
            b.link.CloseRoboDK();b.disconnect()
        # Fresh module objects must be resolved against the final profile.
        for name in ['repair_common','collision_validator','scoped_collision_map']:sys.modules.pop(name,None)
    validate_reset()

def validate_reset():
    b=RoboDKExecutionBackend(RUNTIME);rows=[]
    with b.ownership():
        b.connect();initial=b.reset()['snapshot']
        for i in range(5):
            state=read(b.state_file);state['inventory']={k:[] for k in state['inventory']};state['held_screw']={'test':'dirty'}
            state['fastened']=['reset_test'];atomic_json(b.state_file,state)
            from robodk.robomath import transl
            name='M5_FK10_Mount_iso_'+str(69+i%4)
            screw=b._item(name);screw.setParentStatic(b._item('Screwdriver_Axis'));screw.setPose(transl(0,0,1)*screw.Pose())
            if i==4:
                for n in ['R2_socket_head_cap_screw_iso-58','R2_socket_head_cap_screw_iso-59']:
                    b._item(n).setParentStatic(b._item('Screwdriver_Axis'))
            restored=b.reset()['snapshot'];diff=compare_snapshots(initial,restored)
            rows.append({'iteration':i+1,'pass':not diff,'differences':diff,
                         'inventory':sum(len(x) for x in restored['logical_state']['inventory'].values())})
            print('REV2_RESET',rows[-1],flush=True)
        result={'status':'PASS' if all(x['pass'] for x in rows) else 'FAILED','iterations':rows,
                'scope':'Rev2 32-screw simulator reset; includes attachment/pose of all six added screws; not physical recovery motion',
                'RoboDK_version':b.link.Version(),'initial_snapshot':initial}
        atomic_json(VERSION/'Rev2_Reset_Validation.json',result)
        if result['status']!='PASS':raise RuntimeError('Rev2 reset failed')
        atomic_json(RUNTIME/'data/reset_initial_fingerprint.json',initial)
        pins=read(b.integrity_file);pins['initial_fingerprint_sha256']=sha256(RUNTIME/'data/reset_initial_fingerprint.json')
        atomic_json(b.integrity_file,pins);b.disconnect()
    print('REV2_RUNTIME_READY_FOR_GUARDED_SINGLE_TEST',str(RUNTIME),flush=True)

if __name__=='__main__':main()
