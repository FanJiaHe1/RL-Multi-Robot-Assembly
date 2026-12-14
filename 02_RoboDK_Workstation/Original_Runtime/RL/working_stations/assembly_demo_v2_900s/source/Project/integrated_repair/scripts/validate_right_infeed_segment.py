from repair_common import *
from collision_validator import contacts,apply_map
from scoped_collision_map import ScopedCollisionMap
import traceback
r=connect();r.Render(False);r.TIMEOUT=180;r.COM.settimeout(180)
belt=item(r,'Conveyor_A_Infeed');part=item(r,'Base Plat');q0=belt.Joints().list();w0=part.PoseAbs()
result={'status':'IN_PROGRESS','origin_q_mm':q0,'events':[]}
def event(label,**kw):
 result['events'].append({'label':label,**kw});dump('Right_Infeed_Path_Validation.json',result);print(label,kw,flush=True)
try:
 assert q0==[0.0]
 with ScopedCollisionMap(r,['Conveyor_A_Infeed'],'Right_Infeed_0_to_130') as scope:
  for a,b in [(0,5),(5,130)]:
   event('PATH_TEST_START',q0=a,q1=b,sample_mm=5)
   t=time.perf_counter();rc=belt.MoveJ_Test([a],[b],5)
   event('PATH_TEST_RETURN',q0=a,q1=b,result=rc,seconds=time.perf_counter()-t)
   if rc:raise RuntimeError(('Conveyor path collision',rc))
  belt.setJoints([0]);belt.setSpeedJoints(100);event('ACTUAL_MOVE_START')
  t=time.perf_counter();belt.MoveJ([130]);update(r)
  error=float(np.max(abs(np.array(part.PoseAbs().rows)-np.array((transl(-130,0,0)*w0).rows))))
  event('ACTUAL_MOVE_END',seconds=time.perf_counter()-t,part_world_follow_error_mm=error,part_bbox=part.setParam('BoundingBox'))
  assert error<.001
 event('FULL_MAP_RESTORED')
 pairs=contacts(r);event('FINAL_FULL_COLLISION_CHECK',pairs=pairs);assert not pairs
 result['status']='PASS_130MM_INFEED_TRANSPORT';r.Save(str(ROOT/'data/Right_Infeed_Arrived.rdk'),station(r))
except Exception as e:
 result['status']='FAILED';result['error']=str(e);traceback.print_exc()
finally:
 dump('Right_Infeed_Path_Validation.json',result)
 try:
  belt.setJoints(q0);update(r);apply_map(r);r.Save(str(ROOT/'Group14_3Robot_Repaired.rdk'),station(r));event('RESET_SAVED')
 except Exception as e:result['reset_error']=str(e);dump('Right_Infeed_Path_Validation.json',result)
 r.Disconnect()
