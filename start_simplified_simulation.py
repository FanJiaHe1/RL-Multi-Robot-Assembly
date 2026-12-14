"""Run V2 with independent buffer/clamp callbacks and an API joint readback trace."""
import argparse
import csv
import hashlib
import inspect
import json
import math
import sys
import time
from collections import defaultdict
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parent
RUNTIME = ROOT / '02_RoboDK_Workstation/Original_Runtime'
sys.path[:0] = [str(ROOT / '03_Buffer_Controller'), str(RUNTIME / 'Environment')]
import numpy as np
import portable
import yaml
from robodk.robolink import ITEM_TYPE_OBJECT, ITEM_TYPE_ROBOT, ITEM_TYPE_STATION, ITEM_TYPE_TOOL
from robodk.robomath import Mat, invH, point_Zaxis_2_pose, transl
from src.demo_v2 import playback
from src.training.evaluate import rollout

from buffer_controller import check, delta
from simplified_buffer import deploy
from worktable_clamps import WorktableClamps


def snapshot(link, folder, name, center, eye):
    current = link.ViewPose()
    link.setViewPose(invH(point_Zaxis_2_pose(eye, [a-b for a,b in zip(eye,center)], [0,0,1])))
    link.Update()
    link.Command('Snapshot', str(folder / 'evidence' / (name+'.png')))
    link.setViewPose(current)


class LiveChecks:
    def __init__(self, reports):
        self.reports = reports
        self.frozen_frames = defaultdict(list)
        self.fixture_frames = defaultdict(list)
        self.robot_geometries = []
        self.moving_robot_geometries = {}
        self.extra_geometry = []
        self.extra_boxes = {}
        self.pair_counts = 0
        self.collisions = []
        self.buffer_times = {}
        self.workpiece_hold_error = 0

    def setup(self, link):
        self.buf = deploy(link)
        self.clamps = WorktableClamps(link, new=True)
        return self.buf

    def refresh(self, link):
        items = link.ItemList()
        self.robot_geometries = [item for item in items if
            item.Name() in playback.ROBOT_NAMES.values() or
            (item.Type() in (ITEM_TYPE_ROBOT, ITEM_TYPE_TOOL, ITEM_TYPE_OBJECT) and
             item.Name().startswith(('RA2_Gripper_CAD_Slide_', 'RA1_RobotiQ_2F85_Mechanism',
                                     'RA2_ActualCAD_', 'RA1_Gripping_TCP', 'Screwdriver_', 'RA3_Kolver_',
                                     'Demo_H2P5_', 'Demo_Driver_', 'H3_Central_Shaft')))]
        self.extra_geometry = [item for item in link.ItemList(ITEM_TYPE_OBJECT)
                               if item.Name().startswith(('Buffer_Cross_Index_', 'Buffer_Depth_Index_',
                                                          'Buffer_Tray_Geometry_','CAD_', 'Worktable_Clamp_',
                                                          'Buffer_Internal_'))]
        self.extra_boxes = {}
        robots = {actor.item: actor.Name() for actor in self.robot_geometries
                  if actor.Name() in playback.ROBOT_NAMES.values()}
        by_robot=defaultdict(list)
        unowned=[]
        for actor in self.robot_geometries:
            item=actor
            while item.Valid() and item.item not in robots and item.Type()!=ITEM_TYPE_STATION:
                item=item.Parent()
            if item.Valid() and item.item in robots:
                by_robot[robots[item.item]].append(actor)
            else:
                unowned.append(actor)
        self.moving_robot_geometries={name:parts+unowned for name,parts in by_robot.items()}

    @staticmethod
    def intersect(left, right):
        if not left or not right:
            return False
        return all(lo1-.02 <= hi2 and lo2-.02 <= hi1 for lo1,hi1,lo2,hi2 in
                   zip(left['min'],left['max'],right['min'],right['max']))

    def examine(self, link, phase, *, moving_axis=None, changed=False):
        if not self.robot_geometries:
            self.refresh(link)
        if changed or not self.extra_boxes:
            self.extra_boxes = {item.item: item.setParam('BoundingBox') for item in self.extra_geometry}
        actors=self.moving_robot_geometries.get(moving_axis,self.robot_geometries)
        for actor in actors:
            if not actor.Valid() or not actor.Visible():
                continue
            box = actor.setParam('BoundingBox')
            for other in self.extra_geometry:
                if not self.intersect(box, self.extra_boxes[other.item]):
                    continue
                self.pair_counts += 1
                if link.Collision(actor, other):
                    pair = {'phase': phase, 'pair': [actor.Name(),other.Name()]}
                    self.collisions.append(pair)
                    portable.write(self.reports / 'New_Collision_Check.json', self.collision_summary())
                    raise RuntimeError(f'New structure collision: {pair}')

    def collision_summary(self):
        return {'sampled_direct_pairs': self.pair_counts, 'new_collisions': self.collisions,
                'global_collision_check_kept': True,
                'scope': 'Original playback collision map plus sampled new structure versus robot and tool pairs'}

    def at_joint(self, link, task, operation, op, index, count, axis):
        self.frozen_frames[(task,operation)].append(axis.Joints().list())
        if index % 10 == 0 or index == count - 1:
            self.examine(link, op['label'], moving_axis=op['axis'])

    def clamp_start(self, folder, label):
        was_locked = self.clamps.locked
        self.clamps.switch(True, motion_check=lambda phase: self.examine(self.buf.link, phase, changed=True))
        if not was_locked:
            snapshot(self.buf.link, folder, 'worktable_clamps_LOCKED', [2000,0,806], [2410,-540,1300])

    def fixture_sample(self, folder, task, op_index, op, u, exact_pose):
        self.workpiece_hold_error = max(self.workpiece_hold_error, self.clamps.verify_holding())
        if u == 1 or u == 0 or int(u * 20) % 4 == 0:
            actual = self.clamps.datum.PoseAbs()
            check(delta(actual, exact_pose) < .0001, 'Original table trajectory no longer matches')
            self.fixture_frames[(task,op_index)].append({'u':float(u),'matrix_error':delta(actual, exact_pose)})
            self.examine(self.buf.link, op['label'], changed=True)
        if u == 1 and not self.clamps.at_flat():
            snapshot(self.buf.link, folder, 'worktable_clamped_and_tilted', [1990,-20,1010], [2480,-860,1490])

    def clamp_end(self, next_op):
        if self.clamps.at_flat() and (not next_op or next_op['kind'] not in ('fixture_index','fixture_motion')):
            self.clamps.switch(False, motion_check=lambda phase: self.examine(self.buf.link,phase,changed=True))

    def stage_outfeed(self, folder):
        start = time.perf_counter()
        self.refresh(self.buf.link)
        self.buf.callback = lambda _b,phase,n,total: self.examine(self.buf.link, phase, changed=True) if n in (1,total) or n % 8 == 0 else None
        check(self.buf.stage(), 'Buffer is full')
        self.buf.reserve_zone()
        self.buffer_times['prepare_s'] = time.perf_counter() - start
        self.extra_boxes = {}
        target = [2930,-165,875]
        eye = [4380,-3400,2450]
        self.buf.link.setViewPose(invH(point_Zaxis_2_pose(eye,[x-y for x,y in zip(eye,target)],[0,0,1])))

    def released(self, folder, product):
        self.sitting = self.buf.verify_release_support(product)
        base_z = self.buf.link.Item('Base Plat').setParam('BoundingBox')['min'][2]
        plate_z = self.buf.current_tray().Childs()[0].setParam('BoundingBox')['max'][2]
        self.sitting.update({'measured_base_z_mm':base_z,'measured_plate_z_mm':plate_z,
                             'measured_contact_gap_mm':base_z-plate_z})
        check(-.01 <= base_z - plate_z <= 1, 'The product bottom is not seated on the lift tray')
        snapshot(self.buf.link, folder, 'FR5_direct_handoff', [2690,-235,905], [3830,-2300,1800])

    def store(self, folder, product):
        start = time.perf_counter()
        self.buf.clear_zone()
        self.buf.store(product)
        if self.buf.level is not None:
            self.buf.return_tray()
        self.buffer_times['storage_s'] = time.perf_counter() - start
        portable.write(self.reports / 'Direct_Handoff.json', {'release':self.sitting,
            'storage': self.buf.verify_storage(), 'buffer_wall_s':self.buffer_times, 'axis_log':self.buf.log})
        snapshot(self.buf.link, folder, 'direct_product_stored', [3570,-170,930], [5030,-3210,2530])


def hooked_play(checks):
    code = inspect.getsource(playback._play)
    substitutions = (
        ("rate>10:raise ValueError('播放倍率必须在0到10之间')",
         "rate>20:raise ValueError('播放倍率必须在0到20之间')"),
        ('else:apply_demo_layout(r)', 'else:apply_demo_layout(r)\n            buffer=checks.setup(r)'),
        ("action=cache['actions'][name]", "action=cache['actions'][name]\n"
         "                    checks.refresh(r)\n"
         "                    if name=='OUTPUT_LOAD':checks.stage_outfeed(folder)"),
        ("for op in action['ops']:", "for operation_index, op in enumerate(action['ops']):"),
        ("if kind in ['motion','axis']:\n                            axis=items",
         "if kind=='axis' and name=='OUTPUT_CONVEY':\n"
         "                            checks.store(folder, r.Item('Demo_Finished_Product'))\n"
         "                            entry['execution_backend']='PHYSICAL_LIFT_TRAY'\n"
         "                        elif kind in ['motion','axis']:\n                            axis=items"),
        ("axis.setJoints(q)\n", "axis.setJoints(q)\n"
         "                                    if kind=='motion':checks.at_joint(r,name,operation_index,op,index,count,axis)\n"),
        ("obj.setParentStatic(items[op['parent']]);obj.setPoseAbs(Mat(op['final']));attached.pop(op['item'],None)",
         "receiver=buffer.current_tray() if name=='OUTPUT_LOAD' else items[op['parent']]\n"
         "                            obj.setParentStatic(receiver);obj.setPoseAbs(Mat(op['final']));attached.pop(op['item'],None)\n"
         "                            if name=='OUTPUT_LOAD':checks.released(folder,obj)"),
        ("elif kind in ['fixture_index','fixture_motion']:\n",
         "elif kind in ['fixture_index','fixture_motion']:\n"
         "                            checks.clamp_start(folder,op['label'])\n"),
        ("else:items[op['frame']].setPoseAbs(pose)\n",
         "else:items[op['frame']].setPoseAbs(pose)\n"
         "                                checks.fixture_sample(folder,name,operation_index,op,u,pose)\n"),
        ("                        elif kind=='product_group':",
         "                            checks.clamp_end(action['ops'][operation_index+1] if operation_index+1<len(action['ops']) else None)\n"
         "                        elif kind=='product_group':"),
    )
    for old,new in substitutions:
        check(code.count(old)==1,f'Frozen V2 playback anchor changed: {old.strip()}')
        code = code.replace(old,new.replace('checks.','final_guard.'),1)
    # Tool swaps are part of the frozen original. Refresh only geometry handles
    # after a swap, without changing the active tool or controller.
    anchor = "items={x.Name():x for x in r.ItemList()};nr['RA3']=NumericalRobot(robots['RA3'])"
    code = code.replace(anchor,anchor+";final_guard.refresh(r)")
    scope = dict(vars(playback), final_guard=checks)
    exec(compile(code, '<frozen_v2_with_tray_index_hooks>', 'exec'), scope)
    return scope['_play']


def expected_joint_samples(op, rate):
    qs = np.asarray(op['qs'])
    count = max(2,math.ceil(op['duration_s']/rate*25)+1,
                math.ceil(float(np.sum(np.max(abs(np.diff(qs,axis=0)),axis=1)))/4)+1,
                25 if op.get('spindle_turns') else 2)
    tangents = playback.path_tangents(qs)
    for u in np.linspace(0,1,count):
        if op.get('time_profile'):
            yield playback.joint_at(op,u)[0]
        else:
            yield playback.interpolate_samples(qs,float(u),tangents)


def check_joints(folder, actions, selected, checks, rate):
    assert not any(not samples for samples in checks.frozen_frames.values())
    rows = []
    for task in selected:
        for n, op in enumerate(actions.get(task, {}).get('ops', [])):
            if op['kind'] != 'motion':
                continue
            expected = np.asarray(list(expected_joint_samples(op,rate)))
            actual = np.asarray(checks.frozen_frames.get((task,n), []))
            error = float(np.max(abs(expected-actual))) if expected.shape == actual.shape else None
            rows.append({'task':task,'original_operation':n,'axis':op['axis'],'operation':op['label'],
                         'expected_samples':len(expected),'api_readback_samples':len(actual),
                         'max_delta_deg':error,'status':'PASS' if error is not None and error <= 1e-6 else 'FAIL'})
    for (task, n), samples in checks.fixture_frames.items():
        error = max(sample['matrix_error'] for sample in samples)
        rows.append({'task':task,'original_operation':n,'axis':'WORKTABLE',
                     'operation':actions[task]['ops'][n]['label'],
                     'expected_samples':len(samples),'api_readback_samples':len(samples),
                     'max_delta_deg':None,'status':'PASS' if error < .0001 else 'FAIL'})
    with (folder/'Original_Path_Regression.csv').open('w',encoding='utf-8-sig',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    return rows


def digest(path):
    block = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda:stream.read(1024*1024),b''):
            block.update(chunk)
    return block.hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--rate',type=float,default=20)
    parser.add_argument('--port',type=int,default=20642)
    args=parser.parse_args()
    reports=ROOT/'05_Test_Results'/datetime.now().strftime('PPO_%Y%m%d_%H%M%S')
    reports.mkdir()
    logs=ROOT/'05_Test_Results'
    portable.write(logs/'Current_Full_Run.json',{'folder':str(reports)})
    exe = portable.robodk_executable(True)
    config=playback.DEMO/'config/paths.yaml'
    runtime_cfg=yaml.safe_load(config.read_text(encoding='utf-8'))
    runtime_cfg.update(robodk_executable=exe,robodk_port=args.port)
    config.write_text(yaml.safe_dump(runtime_cfg,sort_keys=False),encoding='utf-8')
    portable.write(playback.DEMO/'data/session_root.json',{'result_folder':str(reports)})
    row,kind=portable.chosen('ppo')
    env,policy,payload,checkpoint=portable.load_policy(row,kind)
    try:
        result=rollout(env,policy,202)
        events=list(env.action_events)
    finally:
        env.close()
    frozen_files = portable.read(ROOT/'Manifests/Frozen_Invariants.json')['runtime_files']
    policy_ref=portable.read(RUNTIME/'Results/PPO_Selected_Policy.json')['result']
    behavior_fields=['success','action_trace','modeled_makespan_s','config_hash','tasks_completed','screws_completed']
    pinned=[
        checkpoint.relative_to(RUNTIME),
        Path('RL/config/assembly_demo_v2_900s.yaml'),Path('RL/config/assembly_demo_v2_900s/ppo.yaml'),
        Path('RL/models/model_index.json'),Path('RL/src/demo_v2/playback.py'),Path('RL/src/demo_v2/positioner.py'),
        Path('RL/src/demo_v2/trajectory.py'),Path('RL/src/demo_v2/planner.py'),
        Path('RL/working_stations/assembly_demo_v2_900s/data/trajectory_cache.json')]
    pins=[]
    for file in pinned:
        before,after=frozen_files[file.as_posix()],digest(RUNTIME/file)
        pins.append({'file':str(file),'original_sha256':before,'actual_sha256':after,'matches':before==after})
    integrity=dict(behavior_matches=all(result[key]==policy_ref[key] for key in behavior_fields),
                   files=pins,selected_actions=result['action_trace'],original_actions=policy_ref['action_trace'],
                   frozen_model_seconds=result['modeled_makespan_s'])
    portable.write(logs/'PPO_Integrity_Check.json',integrity)
    check(integrity['behavior_matches'] and all(r['matches'] for r in pins),'Original PPO or trajectories differ')
    scenario=yaml.safe_load((portable.RL/'config/assembly_demo_v2_900s.yaml').read_text(encoding='utf-8'))
    names={a['action_id']:a['name'] for a in scenario['actions']}
    archive=portable.read(playback.DEMO/'data/trajectory_cache.json')
    actions=dict(archive['actions'],**archive.get('alternatives',{}))
    selected=[names[event['action_id']] for event in sorted(events,key=lambda e:(e['start_process_s'],e['action_id']))]
    checks=LiveChecks(reports)
    playback._play=hooked_play(checks)
    try:
        replay=playback.play(portable.RL,events,result,args.rate,'ppo_simplified_layout')
        replay['playback_rate']=args.rate
        portable.write(logs/'Full_Simulation_Result.json',replay)
        check(replay['status']=='ANIMATION_READY' and replay['reset_passed'],'Full V2 assembly or original Reset failed')
    finally:
        rows=check_joints(logs,actions,selected,checks,args.rate)
        portable.write(logs/'New_Collision_Check.json',checks.collision_summary())
        if hasattr(checks,'clamps'):
            portable.write(logs/'Worktable_Clamp_Results.json',{'cycles':checks.clamps.events,
                    'fixture_samples':sum(map(len,checks.fixture_frames.values())),
                    'max_relative_coordinate_error_mm':checks.workpiece_hold_error})
    check(all(row['status']=='PASS' for row in rows),'At least one frozen trajectory readback differs')


if __name__=='__main__':
    main()





