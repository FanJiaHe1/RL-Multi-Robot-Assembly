"""RA3-only offline fastening adapter. Source station and production gates preserved.

fasten_one / fasten_batch require the existing single-owner backend. Diagnostic
pickup is distinct from a complete fastening and cannot complete an RL action.
"""
from __future__ import annotations
import argparse
from contextlib import contextmanager, redirect_stdout, redirect_stderr
from datetime import datetime, timedelta, timezone
import importlib
import json
import math
from pathlib import Path
import shutil
import sys
import time
import uuid

PROJECT = Path(__file__).resolve().parents[1]
LEGACY_PROJECT = PROJECT
RL = Path(__file__).resolve().parents[5]
sys.path.insert(0, str(RL))
sys.dont_write_bytecode = True
from src.backends.robodk_backend import RoboDKExecutionBackend, DispatchRejected, atomic_json, sha256, compare_snapshots
from src.assembly.first_feed import copied_helpers, run_first_feed
from src.assembly.motion_trace import motion_trace
from src.reporting.session_results import write_csv

GROUPS = {'M1': ('Support Base', 'Base Plat'), 'M2': ('Lead Screw', 'Support Base'),
          'M3': ('Lead Screw Motor', 'Base Plat'), 'M4': ('Adapter Platform', 'Lead Screw'),
          'M7': ('Worm Gear', 'Legacy6_Worm_Combined_REFERENCE_ONLY'),
          'M8': ('Robotic Arm Mounting Plate', 'Worm Gear')}
REV2 = RL.parent / 'Assembly_Logic_Handover_20261115_Rev2'
TOOL_MODES = {3: 'MODE_H3', 4: 'MODE_H4', 5: 'MODE_H5'}


def supported_tool_mode(hex_mm):
    # Never truncate 2.5 to 2, or treat a telescopic H3 bit as an H2.5 bit.
    if hex_mm not in TOOL_MODES:
        raise DispatchRejected('H2P5_EXCHANGE_AND_CLAMP_GATE: no validated tool/TCP for hex ' + str(hex_mm))
    return TOOL_MODES[hex_mm]


def read(path):
    return json.loads(Path(path).read_text(encoding='utf-8-sig'))


def resolve_parameters(config, screw):
    pitch = config['screw_pitch'] if config['screw_pitch'] is not None else screw.get('nominal_pitch_mm')
    depth = config['insertion_depth']
    depth_source = 'EXPLICIT_SIMULATION_ONLY_OVERRIDE'
    if depth is None:
        depth = screw.get('thread_engagement_mm')
        depth_source = 'REV2_LOCAL_CAD_ENGAGEMENT_NOT_ROBOT_VALIDATION'
    if depth is None:
        depth = config.get('simulation_only_engagement_override_mm', {}).get(screw.get('task_id'))
        depth_source = 'SIMULATION_ONLY_DEMONSTRATION_NOT_MEASURED_ENGAGEMENT'
    if any(type(v) not in (int, float) or not math.isfinite(v) or v <= 0 for v in [pitch, depth]):
        raise ValueError('Missing positive pitch/depth; supply explicit SIMULATION_ONLY values')
    turns = config['screw_turns'] if config['screw_turns'] is not None else depth / pitch
    if type(turns) not in (int, float) or not math.isfinite(turns) or not 0 < turns <= 100 or abs(turns*pitch-depth) > 1e-7:
        raise ValueError('turns * pitch must equal depth; finite 0 < turns <= 100 required')
    if config['screw_rotation_direction'] != 'CCW_VIEW_FROM_TOOL_TOWARD_SCREW_HEAD' or config['rotation_sign_about_insertion_axis'] != -1:
        raise ValueError('This reviewed implementation uses the specified CCW observer convention')
    for name in ['approach_distance','retract_distance','rotation_speed','motion_timeout_s',
                 'linear_speed_mm_s','joint_speed_deg_s','linear_acceleration_mm_s2','joint_acceleration_deg_s2']:
        value = config[name]
        if type(value) not in (int,float) or not math.isfinite(value) or value <= 0:
            raise ValueError('Invalid simulation parameter: ' + name)
    return {'screw_pitch': pitch, 'insertion_depth': depth, 'screw_turns': turns,
            'feed_speed_mm_s': pitch * config['rotation_speed'] / 60,
            'insertion_depth_source': depth_source,
            'parameter_evidence': 'SIMULATION_ONLY_WITH_SOURCE_NOMINAL_PITCH',
            'physical_tightening_direction_correct': False}


def build_catalog():
    """Cross-check the existing registry against native BOM and source unit mapping."""
    inventory = read(LEGACY_PROJECT / 'data/External_Screw_Inventory.json')
    source = read(LEGACY_PROJECT / 'data/Screw_Positions_and_Tools.json')['screws']
    original = {s['screw_id']: s for s in source}
    source_path = RL.parent / 'SB_IAR_ScrewFeed/Project/integrated_repair/models/Reference_Runtime/Data/All_PiPER_Station_Configuration.json'
    units = read(source_path)['units']
    unit_by_host = {u['host']: u for u in units}
    actions = read(RL / 'config/actions.yaml')['actions']
    output, seen = [], set()
    for task, (host, receiver) in GROUPS.items():
        unit = unit_by_host[host]
        # The old receiver label is retained as evidence, not silently remapped
        # across the M5/M6 split into a different mechanical joint.
        receiver = unit['receiver']
        action = next(a for a in actions if a['task_id'] == task + '_FASTEN')
        selected = [r for r in inventory if r['group'] == host]
        ids = {r['rdk_name'] for r in selected}
        if ids != set(action['screws']) or ids != {s['rdk_name'] for s in unit['screws']}:
            raise ValueError('Registry/BOM/unit assignment mismatch: ' + task)
        for row in selected:
            native = original[row['screw_id']]
            if row['rdk_name'] in seen:
                raise ValueError('Screw assigned twice')
            seen.add(row['rdk_name'])
            for key in ['group','config','hex_bit_mm','native_transform','native_insertion_axis']:
                if row[key] != native[key]:
                    raise ValueError('Native screw evidence mismatch: ' + key)
            output.append(dict(row, task_id=task, hole_id=task + '/' + row['screw_id'], receiver=receiver,
                allocation_status='BOM_AND_REGISTRY_CROSSCHECK_PASS',
                hole_status='CANDIDATE_FROM_NATIVE_SCREW_TRANSFORM_NOT_LIVE_BORE_APPROVAL',
                production_status='BLOCKED', original_unit_receiver=unit['receiver']))
    if len(seen) != len(inventory):
        raise ValueError('Unallocated screw stock')
    legacy = {r['screw_id']: r for r in output}
    revision = read(REV2/'Screw_Map.json')
    manifest = {x['path']: x for x in read(REV2/'Package_Manifest.json')}
    checked = {}
    for name in ['Screw_Map.json', 'Geometry_Import_Manifest.json', 'Tool_And_Clamp_Contract.json',
                 'Assembly_Process_Map.json', 'Evidence/Fastener_Endpoint_Validation.json']:
        digest = sha256(REV2/name)
        if digest != manifest[name]['sha256']:
            raise ValueError('Rev2 release hash mismatch: '+name)
        checked[name] = digest
    output = []
    for new in revision['screws']:
        if new['classification'] not in ['INHERITED_EXTERNAL_FASTENING','ADDED_EXTERNAL_FASTENING']:
            continue
        sid = new['native_instance']; old = legacy.get(sid); task = new['image_process']
        if old:
            if old['task_id'] != task or old['rdk_name'] != new['rdk_inherited_item_name']:
                raise ValueError('Rev2 task association mismatch: '+sid)
            row = dict(old)
            row['legacy_native_transform'] = old['native_transform']
            row['station_geometry_status'] = ('UNCHANGED_SCREW_TARGET_ONLY' if not compare_snapshots(
                old['native_transform'], new['native_body_pose_mm'], tolerance=1e-7) else 'REV2_IMPORT_REQUIRED')
        else:
            row = {'screw_id':sid, 'rdk_name':new.get('suggested_new_item_name') or new['copy_instance'],
                   'task_id':task, 'hole_id':task+'/'+sid, 'receiver':'REV2_MAPPING_REQUIRES_RUNTIME_IMPORT',
                   'group':'REV2_MAPPING_REQUIRES_RUNTIME_IMPORT', 'production_status':'BLOCKED',
                   'station_geometry_status':'REV2_IMPORT_REQUIRED', 'socket_engagement_mm':None,
                   'head_type':'ISO 4762 socket head cap screw', 'allocation_status':'NEW_REV2_EXTERNAL_FASTENER'}
        row.update(native_transform=new['native_body_pose_mm'], nominal_pitch_mm=new['pitch_mm'],
            hex_bit_mm=new['tool_hex_mm'], revision='REV2',
            thread_engagement_mm=new.get('local_geometry_verification',{}).get('thread_engagement_mm'),
            hole_status='REV2_CAD_EVIDENCE_ONLY_NOT_CURRENT_RA3_TRAJECTORY',
            rev2_evidence=new)
        output.append(row)
    if len(output)!=32 or len({r['screw_id'] for r in output})!=32:
        raise ValueError('Rev2 must contain exactly 32 distinct external fasteners')
    runtime_contract=PROJECT/'data/Rev2_Runtime_Import.json'
    if runtime_contract.exists():
        contract=read(runtime_contract)
        if contract.get('geometry_imported') is not True or contract.get('external_screw_count')!=32:
            raise ValueError('Incomplete Rev2 runtime import')
        runtime_inventory={r['screw_id']:r for r in read(PROJECT/'data/External_Screw_Inventory.json')}
        if set(runtime_inventory)!={r['screw_id'] for r in output}:raise ValueError('Rev2 runtime stock mismatch')
        for row in output:
            runtime=runtime_inventory[row['screw_id']]
            if compare_snapshots(row['native_transform'],runtime['native_transform'],tolerance=1e-7):
                raise ValueError('Rev2 runtime target mismatch')
            for key in ['group','rdk_name','socket_engagement_mm','head_type','inventory_world_pose','inventory_parent']:
                row[key]=runtime[key]
            row['station_geometry_status']='REV2_IMPORTED_NOT_TRAJECTORY_VALIDATED'
    return output, {'revision':'REV2', 'native_discrete_fasteners':56,
        'external_candidates':32, 'existing_runtime_inventory':26, 'preassembled_ISO':20,
        'in_place_NEZI_clamps':4, 'source_unit_sha256':sha256(source_path), 'release_hashes':checked,
        'note':'32 external screws plus four already-present H2.5 clamps; no new clamp screw consumption. CAD evidence does not validate current robot paths.'}


class ScrewFastener:
    def __init__(self, backend, config, folder, catalog):
        backend._assert_owner()
        self.b, self.r, self.config, self.folder, self.catalog = backend, backend.link, config, Path(folder), catalog
        self.c = importlib.import_module('repair_common')
        self.v = importlib.import_module('collision_validator')
        self.scope = importlib.import_module('scoped_collision_map').ScopedCollisionMap
        self.toolmod = importlib.import_module('screw_tool_controller')
        self.scheduler = importlib.import_module('zone_scheduler').ZoneScheduler()
        self.controller = importlib.import_module('robot_controller').RobotController(self.r, self.scheduler)
        self.rb = self.c.item(self.r, 'RA3_PiPER')
        self.tool = self.c.item(self.r, 'Screwdriver_TCP')
        self.spindle = self.c.item(self.r, 'Screwdriver_Axis')
        self.spindle_initial = self.spindle.Pose()
        self.rb.setPoseTool(self.tool); self.rb.setPoseFrame(self.rb.Parent())
        self.rb.setSpeed(config['linear_speed_mm_s'],config['joint_speed_deg_s'],
                         config['linear_acceleration_mm_s2'],config['joint_acceleration_deg_s2'])
        self.initial_arms = {n: self.c.item(self.r,n).Joints().list() for n in ['RA1_PiPER','RA2_FR5','RA3_PiPER']}
        self.token = None
        self.moves, self.frames, self.pictures, self.rows = [], [], [], []
        self.active_row = None

    def tcp_world(self):
        return self.rb.PoseAbs()*self.rb.SolveFK(self.rb.Joints())*self.rb.PoseTool()

    def check(self, label):
        self.b._assert_owner()
        if self.r.RunMode() != self.c.RUNMODE_SIMULATE:
            raise DispatchRejected('Offline simulation only')
        for n in ['RA1_PiPER','RA2_FR5']:
            if compare_snapshots(self.initial_arms[n],self.c.item(self.r,n).Joints().list()):
                raise DispatchRejected('Waiting robot moved: ' + n)
        self.r.Update()
        pairs=[[a.Name(),b.Name(),i,j] for a,b,i,j in self.r.CollisionPairs()] if self.r.Collisions() else []
        if pairs:
            if self.active_row is not None:
                self.active_row['collision_status']='COLLISION';self.active_row['collision_pairs']=pairs
            raise DispatchRejected(str((label, 'collision', pairs)))
        bad=self.v.bounds(self.r,[self.rb,self.spindle])
        if bad: raise DispatchRejected(str((label,'workspace',bad)))
        if self.token:self.scheduler.heartbeat('RA3',self.token,lease_seconds=self.config['motion_timeout_s']+60)

    def acquire(self):
        if self.token:
            self.scheduler.verify('RA3',self.token)
            return
        self.token=self.scheduler.submit('RA3',eligible=True)
        waiting={n: not compare_snapshots(q,self.c.item(self.r,{'RA1':'RA1_PiPER','RA2':'RA2_FR5'}[n]).Joints().list())
                 for n,q in [('RA1',self.initial_arms['RA1_PiPER']),('RA2',self.initial_arms['RA2_FR5'])]}
        granted=self.scheduler.grant(waiting,lease_seconds=self.config['motion_timeout_s']+60)
        if not granted or granted['token']!=self.token:raise DispatchRejected('RA3 shared zone not granted')

    def select_tool(self, row):
        requested = supported_tool_mode(row['hex_bit_mm'])
        original=self.toolmod.update
        def checked(link):
            original(link)
            self.check('tool_selection')
        self.toolmod.update=checked
        try:
            with self.scope(self.r,['H4_Telescopic_Sleeve_CONCEPT','H5_Telescopic_Sleeve_CONCEPT'],'Screw_Mode_Selection'):
                tool=self.toolmod.ScrewToolController(self.r)
                tool.select(requested,zone_clear=True,animate=False)
                mode=tool.match_bom(row)
        finally:self.toolmod.update=original
        if abs(self.tool.PoseTool()[2,3]-mode['tcp_z_mm'])>1e-6:raise DispatchRejected('Mode/TCP mismatch')
        self.check('selected_tool')

    def move(self, label, kind, target, required_objects=()):
        """Reuse native collision tests AND the existing leased RobotController."""
        self.check(label+'_before')
        q0=self.rb.Joints().list()
        if kind=='MoveJ':
            rc=self.v.official_joint_test(self.rb,q0,target)
            segment={'kind':kind,'joints':target}
        else:
            relative=self.c.invH(self.rb.PoseAbs())*target
            rc=self.v.official_linear_test(self.rb,q0,relative)
            segment={'kind':kind,'relative_target':relative.rows}
        if rc!=0:raise DispatchRejected(str((label,'trajectory_failed',rc)))
        path_id='RA3_SIM_'+label+'_'+uuid.uuid4().hex[:8]
        path={'status':'PASS','verification_scope':'CURRENT_SCENE_NATIVE_PATH_TEST_ONLY',
              'fingerprint':self.controller.fingerprint(),'owner':'RA3','robot':'RA3_PiPER',
              'start_joints':q0,'required_world_poses':{n:self.c.item(self.r,n).PoseAbs().rows for n in required_objects},
              'segments':[segment],'source':str(Path(__file__)), 'native_execution_complete':False}
        registry_path=PROJECT/'data/Validated_Paths.json'
        registry=read(registry_path);registry[path_id]=path;atomic_json(registry_path,registry)
        t0=self.r.SimulationTime();wall=time.perf_counter()
        record={'label':label,'kind':kind,'path_id':path_id,'status':'STARTED','sim_start_s':t0}
        self.moves.append(record)
        try:
            self.controller.execute(path_id,self.token)
            self.check(label+'_after')
            record.update(status='EXECUTED',simulation_time_s=self.r.SimulationTime()-t0,wall_s=time.perf_counter()-wall)
            path['native_execution_complete']=True
        except BaseException as e:
            record.update(status='FAILED',error=repr(e));path.update(status='BLOCKED',error=repr(e));raise
        finally:
            registry[path_id]=path;atomic_json(registry_path,registry)
            atomic_json(self.folder/'native_motion_records.json',self.moves)

    def find_approach(self,pick,approach,allow_roll_search=True):
        home=self.rb.Joints().list();lo,hi,_=self.rb.JointLimits()
        for k in range(6 if allow_roll_search else 1):
            p=pick*self.c.rotz(k*math.pi/3);a=approach*self.c.rotz(k*math.pi/3)
            raw=self.rb.SolveIK_All(self.c.invH(self.rb.PoseAbs())*a,self.rb.PoseTool(),self.c.eye(4))
            candidates=raw.tr().rows if raw.size(1) else []
            candidates=[q[:6] for q in candidates if all(l<=v<=h for v,l,h in zip(q[:6],lo.list(),hi.list()))]
            candidates.sort(key=lambda q:sum((x-y)**2 for x,y in zip(q,home)))
            for q in candidates[:2]:
                with self.scope(self.r,['RA3_PiPER'],'Screw_Pick_Candidate'):
                    rcj=self.v.official_joint_test(self.rb,home,q)
                    rcl=self.v.official_linear_test(self.rb,q,self.c.invH(self.rb.PoseAbs())*p) if rcj==0 else None
                if rcj==0 and rcl==0:return q,p,a
        raise DispatchRejected('No collision-free pickup approach')

    def snapshot(self,name,target):
        c=self.c
        camera=[target[0]+330,target[1]-400,target[2]+230]
        z=[camera[i]-target[i] for i in range(3)]
        view=c.invH(c.point_Zaxis_2_pose(camera,z,[0,0,1]))
        self.r.setViewPose(view);self.r.Render(True);self.r.Update()
        path=self.folder/name
        response=self.r.Command('Snapshot',str(path))
        self.r.Render(False)
        if not path.is_file():raise RuntimeError('Screenshot failed: '+str(response))
        self.pictures.append({'file':name,'scope':name,'target':target})

    def pickup(self,row):
        screw=self.c.item(self.r,row['rdk_name'])
        track=next(x for x in self.c.read('Screw_Infeed_Configuration.json')['tracks'] if row['rdk_name'] in x['screws'])
        if screw.Parent().Name()!=track['axis'] or any(abs(a-b)>.01 for a,b in zip(screw.PoseAbs().Pos()[:2],track['first_pick_xyz'][:2])):
            raise DispatchRejected('Screw has not been presented at the verified pickup point')
        self.select_tool(row)
        C=self.c.Mat([[0,0,1,0],[1,0,0,0],[0,1,0,0],[0,0,0,1]])
        pick=screw.PoseAbs()*self.c.transl(row['socket_engagement_mm'],0,0)*C
        app=pick*self.c.transl(0,0,-self.config['approach_distance'])
        q,pick,app=self.find_approach(pick,app)
        self.snapshot('01_before_pickup.png',screw.PoseAbs().Pos())
        self.move('PICK_APPROACH','MoveJ',q,[row['rdk_name']])
        self.move('PICK_SOCKET','MoveL',pick,[row['rdk_name']])
        if compare_snapshots(self.tcp_world().rows,pick.rows,tolerance=.01):raise DispatchRejected('Pickup TCP alignment failed')
        before=screw.PoseAbs()
        screw.setParentStatic(self.spindle)
        if compare_snapshots(before.rows,screw.PoseAbs().rows,tolerance=.0001):raise DispatchRejected('Pickup changed screw world pose')
        self.check('attachment')
        held=self.c.invH(self.tcp_world())*screw.PoseAbs()
        self.move('PICK_LIFT','MoveL',app,[row['rdk_name']])
        if screw.Parent().Name()!=self.spindle.Name() or compare_snapshots((self.tcp_world()*held).rows,screw.PoseAbs().rows,tolerance=.001):
            raise DispatchRejected('Screw did not rigidly follow the actual robot motion')
        state=read(self.b.state_file);lane='H'+str(row['hex_bit_mm'])
        if row['rdk_name'] not in state['inventory'][lane]:raise DispatchRejected('Inventory mismatch at pickup')
        state['inventory'][lane].remove(row['rdk_name']);state['held_screw']={'robot':'RA3','screw':row['rdk_name']}
        atomic_json(self.b.state_file,state)
        self.active_row.update(pickup_status='PASS',pickup_world_pose=before.rows,held_world_pose=screw.PoseAbs().rows,
                               inventory_after_pickup=len(state['inventory'][lane]),motion_status='PICK_APPROACH_SOCKET_LIFT_EXECUTED')
        self.snapshot('02_after_pickup.png',screw.PoseAbs().Pos())
        return screw,held

    def require_assembly(self,row):
        if row['station_geometry_status']=='REV2_IMPORT_REQUIRED':
            raise DispatchRejected('REV2_RUNTIME_IMPORT_REQUIRED: '+row['screw_id'])
        if row['task_id'] in ['M7','M8']:
            gates=read(RL/'data/M5_M6_Interface_Decision.json')
            if gates['status']!='CONFIRMED':raise DispatchRejected('M5/M6 interface gates remain unresolved')
        final={p['name']:p for p in self.c.read('Final_CAD_Poses.json')}
        fixture=self.c.item(self.r,'Central_Fixture_Product_Datum')
        errors=[]
        for name in [row['group'],row['receiver']]:
            if name not in final:
                errors.append(name+': unresolved current receiver mapping');continue
            item=self.c.item(self.r,name)
            expected=fixture.PoseAbs()*self.c.Mat(final[name]['pose'])
            if compare_snapshots(expected.rows,item.PoseAbs().rows,tolerance=.001):
                errors.append(name+': not at required assembly pose; current parent='+item.Parent().Name())
        if errors:raise DispatchRejected('ASSEMBLY_PRECONDITION: '+'; '.join(errors))
        # Do not add a Base/fixture contact exception. The existing full map must pass.
        self.v.apply_map(self.r);self.check('assembly_precondition_full_collision_map')
        return fixture.PoseAbs()*self.c.Mat(final[row['group']]['pose'])*self.c.Mat(row['native_transform'])

    def insert(self,row,screw,held,final,parameters):
        """Native asynchronous MoveL; spindle angle follows measured TCP advance."""
        c=self.c;angle_total=-2*math.pi*parameters['screw_turns'];depth=parameters['insertion_depth']
        start_screw=final*c.transl(-depth,0,0)*c.rotx(-angle_total)
        start_tcp=start_screw*c.invH(held)
        above=start_tcp*c.transl(0,0,-self.config['approach_distance'])
        # No teleport to an IK solution: every transfer uses native J/L execution.
        q,_,_=self.find_approach(start_tcp,above,allow_roll_search=False)
        self.move('HOLE_APPROACH','MoveJ',q,[row['group'],row['receiver']])
        # find_approach may select a different roll for pickup; fastening must
        # retain the exact roll used to derive the final CAD screw orientation.
        self.move('INSERT_START','MoveL',start_tcp,[row['group'],row['receiver']])
        if compare_snapshots(start_screw.rows,screw.PoseAbs().rows,tolerance=.001):raise DispatchRejected('Held screw/hole axis or roll mismatch')
        self.snapshot('insertion_before.png',screw.PoseAbs().Pos())
        self.toolmod.ScrewToolController.thread_frames(parameters['screw_pitch'],depth)  # Existing parameter validation.
        end_tcp=start_tcp*c.transl(0,0,depth)
        relative=c.invH(self.rb.PoseAbs())*end_tcp
        rc=self.v.official_linear_test(self.rb,self.rb.Joints().list(),relative)
        if rc!=0:raise DispatchRejected('Insertion MoveL path failed: '+str(rc))
        self.check('insert_before');self.rb.setSpeed(parameters['feed_speed_mm_s'])
        ratio=self.r.SimulationSpeed();self.r.setSimulationSpeed(1)
        origin=start_tcp.Pos();axis=start_tcp.VZ();last_angle=0.;mid=False
        spindle_start_pose=self.spindle.Pose()
        start_time=self.r.SimulationTime();wall=time.perf_counter()
        try:
            self.rb.MoveL(relative,blocking=False)
            while True:
                pose=self.tcp_world();advance=sum((p-o)*a for p,o,a in zip(pose.Pos(),origin,axis))
                fraction=max(0.,min(1.,advance/depth));angle=angle_total*fraction
                if abs(angle-last_angle)>math.radians(self.config['max_animation_angle_step_deg'])+1e-5:
                    self.rb.Stop();raise DispatchRejected('Animation sampling lag exceeds reviewed angular step')
                self.spindle.setPose(spindle_start_pose*c.rotz(angle))
                self.check('synchronized_insertion')
                self.frames.append({'tcp_world':pose.rows,'advance_mm':advance,'angle_deg':math.degrees(angle),
                                    'screw_world':screw.PoseAbs().rows,'simulation_time':self.r.SimulationTime()})
                self.active_row['actual_turns']=abs(angle)/(2*math.pi);last_angle=angle
                if fraction>=.5 and not mid:
                    self.snapshot('insertion_middle.png',screw.PoseAbs().Pos());mid=True
                if not self.rb.Busy():break
                if time.perf_counter()-wall>self.config['motion_timeout_s']:
                    self.rb.Stop();raise TimeoutError('Insertion timed out')
                time.sleep(.02)
            if abs(advance-depth)>.01 or compare_snapshots(final.rows,screw.PoseAbs().rows,tolerance=.001):
                raise DispatchRejected('Incomplete feed or wrong final CAD pose')
            self.active_row['insertion_simulation_time_s']=self.r.SimulationTime()-start_time
            self.active_row['motion_status']='PICK_TRANSFER_NATIVE_MOVEL_INSERT_EXECUTED'
            screw.setParentStatic(self.c.item(self.r,row['group']))
            self.check('release');self.active_row['release_status']='PASS'
            if compare_snapshots(final.rows,screw.PoseAbs().rows,tolerance=.001):raise DispatchRejected('Release changed final pose')
            self.snapshot('insertion_after.png',screw.PoseAbs().Pos())
            self.move('FASTEN_RETRACT','MoveL',end_tcp*c.transl(0,0,-self.config['retract_distance']))
            self.active_row['retract_status']='PASS'
            self.active_row['final_pose']=screw.PoseAbs().rows
        finally:
            if self.rb.Busy():self.rb.Stop()
            self.toolmod.ScrewToolController(self.r).spindle_stop()
            self.r.setSimulationSpeed(ratio)
            atomic_json(self.folder/'synchronized_insertion_frames.json',self.frames)

    def fasten_one(self,task_id,screw_id,diagnostic_pickup_first=False):
        row=next((r for r in self.catalog if r['task_id']==task_id and screw_id in [r['screw_id'],r['rdk_name']]),None)
        if row is None:raise ValueError('Wrong screw/task association')
        result={'screw_id':row['rdk_name'],'task_id':task_id,'hole_id':row['hole_id'],'pickup_status':'NOT_RUN',
                'motion_status':'NOT_RUN','rotation_direction':self.config['screw_rotation_direction'],'actual_turns':0.,
                'final_pose':None,'collision_status':'NOT_CHECKED','fastening_status':'BLOCKED','release_status':'NOT_RUN',
                'retract_status':'NOT_RUN','RoboDK_SimulationTime':None,'complete_fastening_time_s':None,
                'evidence_level':'SIMULATION_ONLY','physical_tightening_direction_correct':False,'reason':None}
        self.active_row=result;self.rows.append(result)
        t0=self.r.SimulationTime()
        try:
            parameters=resolve_parameters(self.config,row);result['resolved_parameters']=parameters
            supported_tool_mode(row['hex_bit_mm'])
            if row['station_geometry_status']=='REV2_IMPORT_REQUIRED':
                raise DispatchRejected('REV2_RUNTIME_IMPORT_REQUIRED: '+row['screw_id'])
            self.check('start');result['collision_status']='CLEAR_EXECUTED_SCOPE'
            if not diagnostic_pickup_first:self.require_assembly(row)
            self.acquire();screw,held=self.pickup(row)
            final=self.require_assembly(row)
            self.insert(row,screw,held,final,parameters)
            result['fastening_status']='SIMULATED_COMPLETE'
            state=read(self.b.state_file);state['fastened'].append(row['rdk_name']);state.pop('held_screw',None)
            state.setdefault('fastening_evidence',{})[row['rdk_name']]={'scope':'SIMULATION_ONLY','report':str(self.folder),'hole_id':row['hole_id']}
            if all(r['rdk_name'] in state['fastened'] for r in self.catalog if r['task_id']==task_id):
                state['task_status'][task_id+'_FASTEN']='SIMULATED_COMPLETE'
            atomic_json(self.b.state_file,state)
            result['complete_fastening_time_s']=self.r.SimulationTime()-t0
        except BaseException as e:
            result['reason']=str(e)
            print('FASTENING_BLOCKED',str(e),flush=True)
            # No synthetic release, rotation, completion or collision exception.
            if isinstance(e,(KeyboardInterrupt,SystemExit)):raise
        finally:
            result['RoboDK_SimulationTime']=self.r.SimulationTime()-t0
            result['timing_scope']='actual attempted scope including checks; not a complete process time if blocked'
            atomic_json(self.folder/'attempt_results.json',self.rows)
        return result

    def fasten_batch(self,task_id,single_proof):
        if single_proof.get('fastening_status')!='SIMULATED_COMPLETE' or single_proof.get('task_id')!=task_id:
            raise DispatchRejected('Single-screw test must pass before this batch')
        # Require a live single result from this exact controller, not a supplied
        # dictionary with a success flag. Other batches need their own first hole.
        if not any(single_proof is r for r in self.rows):raise DispatchRejected('No live matching single-screw evidence')
        result=[]
        for row in self.catalog:
            if row['task_id']!=task_id or row['rdk_name']==single_proof['screw_id']:continue
            value=self.fasten_one(task_id,row['screw_id'])
            result.append(value)
            if value['fastening_status']!='SIMULATED_COMPLETE':break
        return result


def main():
    global PROJECT
    parser=argparse.ArgumentParser(description='RA3 isolated simulation-only fastening; single before batch')
    parser.add_argument('--task',choices=list(GROUPS),default='M1')
    parser.add_argument('--screw-id',default='socket head cap screw_iso-4')
    parser.add_argument('--batch-after-single',action='store_true')
    parser.add_argument('--config',type=Path,default=PROJECT/'data/screw_fastening_config.json')
    parser.add_argument('--runtime-root',type=Path,help='Explicit versioned offline backend profile; keeps original RL pins unchanged')
    args=parser.parse_args()
    runtime_root=args.runtime_root or RL
    if args.runtime_root:
        PROJECT=runtime_root/'working_stations/replay/Project/integrated_repair'
    config=read(args.config);catalog,bom=build_catalog()
    stamp=datetime.now(timezone(timedelta(hours=8))).strftime('%Y-%m-%d_%H-%M-%S')
    folder=RL/'训练结果/真实装配'/f'{stamp}_RA3_ScrewFastening_{uuid.uuid4().hex[:8]}'
    folder.mkdir(parents=True)
    atomic_json(PROJECT/'data/screw_fastening_latest.json',{'result_folder':str(folder)})
    atomic_json(folder/'screw_fastening_config.json',config)
    atomic_json(folder/'screw_allocation_audit.json',{'catalog':catalog,'audit':bom})
    shutil.copy2(PROJECT/'data/Validated_Paths.json',folder/'Validated_Paths_before.json')
    protected=[RL/'config/actions.yaml',RL/'config/tasks.yaml',RL/'config/environment.yaml',
               RL/'data/M5_M6_Interface_Decision.json',PROJECT/'data/Integrated_Collision_Map.json',
               PROJECT/'scripts/robot_controller.py',PROJECT/'scripts/screw_tool_controller.py',
               RL.parent/'SB_IAR_ScrewFeed/Project/integrated_repair/Group14_3Robot_Repaired.rdk']
    before={str(p):sha256(p) for p in protected}
    b=RoboDKExecutionBackend(runtime_root);controller=None;initial=None;result={};reset_report={}
    with (folder/'execution.log').open('w',encoding='utf-8',buffering=1) as log,redirect_stdout(log),redirect_stderr(log):
        with b.ownership():
            try:
                b.connect();initial=b.reset()['snapshot']
                row=next(r for r in catalog if r['task_id']==args.task and args.screw_id in [r['screw_id'],r['rdk_name']])
                # Only the already-verified first presentation is used. No screw
                # is removed/teleported to make a later queue position accessible.
                feed_id={3:17,4:18,5:19}[row['hex_bit_mm']]
                with motion_trace(folder/'feed_api_trace.json','REV2_FIRST_SCREW_PRESENTATION'):
                    atomic_json(folder/'feed_result.json',run_first_feed(b,feed_id))
                with copied_helpers(b):
                    controller=ScrewFastener(b,config,folder,catalog)
                    with motion_trace(folder/'fastening_api_trace.json','RA3_SINGLE_THEN_CONDITIONAL_BATCH'):
                        result=controller.fasten_one(args.task,args.screw_id,diagnostic_pickup_first=True)
                        if args.batch_after_single and result['fastening_status']=='SIMULATED_COMPLETE':
                            controller.fasten_batch(args.task,result)
                    atomic_json(folder/'state_before_reset.json',b.snapshot())
            except Exception as e:
                result.update(fastening_status='BLOCKED',reason=repr(e));print('TEST_BLOCKED',repr(e),flush=True)
            finally:
                try:
                    restored=b.reset()['snapshot']
                    differences=compare_snapshots(initial,restored) if initial else ['no initial state']
                    reset_report={'status':'PASS' if not differences else 'FAILED','differences':differences}
                    if controller:
                        try:controller.snapshot('03_after_reset.png',[1700,-548,805.25])
                        except Exception as e:reset_report['screenshot_error']=repr(e)
                except Exception as e:reset_report={'status':'FAILED','error':repr(e)}
                atomic_json(folder/'reset_verification.json',reset_report);b.disconnect()
        atomic_json(folder/'protected_input_integrity.json',{'before':before,'unchanged':all(sha256(Path(p))==h for p,h in before.items())})
        attempts=controller.rows if controller else [result]
        rows=[]
        for screw in catalog:
            entry=next((r for r in attempts if r.get('screw_id')==screw['rdk_name']),None)
            rows.append(entry or {'screw_id':screw['rdk_name'],'task_id':screw['task_id'],'hole_id':screw['hole_id'],
                       'pickup_status':'NOT_RUN','motion_status':'NOT_RUN','rotation_direction':config['screw_rotation_direction'],
                       'actual_turns':0,'final_pose':None,'collision_status':'NOT_TESTED',
                       'fastening_status':'BLOCKED_NOT_TESTED','RoboDK_SimulationTime':None,
                       'reason':'Single M1 test has not passed; batch execution not authorized by this test gate.'})
        fields=['screw_id','task_id','hole_id','pickup_status','motion_status','rotation_direction','actual_turns',
                'final_pose','collision_status','fastening_status','RoboDK_SimulationTime','complete_fastening_time_s',
                'release_status','retract_status','reason']
        write_csv(folder/'screw_fastening_results.csv',fields,rows)
        atomic_json(folder/'test_summary.json',{'result':result,'reset':reset_report,'batch_requested':args.batch_after_single,
                    'batch_executed':len(attempts)>1,'counts':{t:sum(r['task_id']==t and r['fastening_status']=='SIMULATED_COMPLETE' for r in rows) for t in GROUPS},
                    'pictures':controller.pictures if controller else [],'production_ready':False,
                    'rev2_counts':{t:sum(r['task_id']==t for r in catalog) for t in sorted({r['task_id'] for r in catalog})},
                    'runtime_inventory':len(read(PROJECT/'data/External_Screw_Inventory.json')),
                    'runtime_root':str(runtime_root),'user_internal_fit_waiver':config['user_authorized_internal_fit_waiver']})
    print(json.dumps({'result_folder':str(folder),'single_status':result.get('fastening_status'),'pickup':result.get('pickup_status'),
                      'reason':result.get('reason'),'reset':reset_report},ensure_ascii=False))
    return 0 if result.get('fastening_status')=='SIMULATED_COMPLETE' and reset_report['status']=='PASS' else 2


if __name__=='__main__':
    for stream in [sys.stdout,sys.stderr]:
        if hasattr(stream,'reconfigure'):stream.reconfigure(encoding='utf-8',errors='replace')
    raise SystemExit(main())
