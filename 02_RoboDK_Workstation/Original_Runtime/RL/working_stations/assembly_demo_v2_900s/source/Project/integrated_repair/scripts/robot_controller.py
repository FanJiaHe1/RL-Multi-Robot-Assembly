"""Only validated paths may execute. Raw RL coordinates and unverified targets are rejected."""
from repair_common import *
from collision_validator import apply_map,contacts,official_joint_test,official_linear_test
from zone_scheduler import ZoneScheduler
import hashlib
class RobotController:
 def __init__(self,r,scheduler=None):self.r=r;self.scheduler=scheduler or ZoneScheduler()
 def fingerprint(self):
  names=['RA1_PiPER','RA2_FR5','RA3_PiPER','Central_Fixture_Product_Datum','Conveyor_A_Infeed_Layout','Conveyor_B_Infeed_Layout','Central_Worktable_OFFICIAL_LIBRARY_400x360x750']
  data=[(n,item(self.r,n).PoseAbs().rows) for n in names]
  data += [(n,item(self.r,n).PoseTool().rows) for n in ['RA1_PiPER','RA2_FR5','RA3_PiPER']]
  data.append(hashlib.sha256((ROOT/'data/Integrated_Collision_Map.json').read_bytes()).hexdigest())
  return hashlib.sha256(json.dumps(data,sort_keys=True).encode()).hexdigest()
 def execute(self,path_id,token):
  registry=read('Validated_Paths.json');path=registry.get(path_id)
  if path is None or path.get('status')!='PASS':raise RuntimeError('Unvalidated path refused: '+path_id)
  if path['fingerprint']!=self.fingerprint():raise RuntimeError('Cell or tool changed; revalidation required')
  owner=path['owner'];self.scheduler.verify(owner,token);rb=item(self.r,path['robot'])
  if max(abs(np.array(rb.Joints().list())-path['start_joints']))>.1:raise RuntimeError('Path start state mismatch')
  for name,pose in path.get('required_world_poses',{}).items():
   if np.max(abs(np.array(item(self.r,name).PoseAbs().rows)-pose))>.01:raise RuntimeError('Workpiece state mismatch: '+name)
  apply_map(self.r)
  try:
   for segment in path['segments']:
    self.scheduler.heartbeat(owner,token)
    if contacts(self.r):raise RuntimeError('Collision before motion')
    if segment['kind']=='MoveJ':
     if official_joint_test(rb,rb.Joints().list(),segment['joints'])!=0:raise RuntimeError('Current-scene MoveJ path validation failed')
     rb.MoveJ(segment['joints'])
    elif segment['kind']=='MoveL':
     pose=Mat(segment['relative_target'])
     if official_linear_test(rb,rb.Joints().list(),pose)!=0:raise RuntimeError('Current-scene MoveL path validation failed')
     rb.MoveL(pose)
    else:raise RuntimeError('Unknown path segment')
    if contacts(self.r):raise RuntimeError('Collision after motion')
  except Exception as ex:self.scheduler.store.fail(str(ex));raise
  return {'path':path_id,'completed':True}
