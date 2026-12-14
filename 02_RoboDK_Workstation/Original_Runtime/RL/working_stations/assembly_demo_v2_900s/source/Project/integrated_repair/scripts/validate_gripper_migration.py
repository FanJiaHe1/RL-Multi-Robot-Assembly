"""Repeat already approved 2 degree following and 0/85 mm opening checks."""
from repair_common import *
from collision_validator import apply_map,contacts
from scoped_collision_map import ScopedCollisionMap
r=connect();r.Render(False)
rb=item(r,'RA1_PiPER');mount=item(r,'RA1_Gripper_Flange_Mount_CONCEPT');grip=item(r,'RA1_RobotiQ_2F85_Mechanism')
q0=rb.Joints().list();g0=grip.Joints().list();out={'status':'IN_PROGRESS','tests':[]}
try:
 assert mount.Parent()==rb and grip.Parent()==mount
 assert np.max(abs(np.array(mount.Pose().rows)-np.eye(4)))<.001
 assert abs(rb.PoseTool().Pos()[2]-150)<.001
 with ScopedCollisionMap(r,['RA1_PiPER'],'Migration_Gripper_Follow'):
  q=q0.copy();q[0]+=2
  rc=rb.MoveJ_Test(q0,q,2);rb.setJoints(q0);assert rc==0;rb.MoveJ(q);update(r)
  err=float(np.max(abs(np.array((invH(rb.PoseAbs()*rb.SolveFK(rb.Joints()))*grip.PoseAbs()).rows)-np.eye(4))))
  assert err<.001;out['tests'].append({'test':'2_degree_follow','result':rc,'error':err})
  assert rb.MoveJ_Test(q,q0,2)==0;rb.setJoints(q);rb.MoveJ(q0)
 with ScopedCollisionMap(r,['RA1_RobotiQ_2F85_Mechanism'],'Migration_Gripper_Open_Close'):
  for target in [0,85]:
   start=grip.Joints().list();rc=grip.MoveJ_Test(start,[target],5);grip.setJoints(start);assert rc==0;grip.MoveJ([target]);update(r)
   out['tests'].append({'test':'gripper_open_close','target':target,'result':rc})
 out['status']='GRIPPER_REPLAY_PASS'
finally:
 rb.setJoints(q0);grip.setJoints(g0);apply_map(r);out['reset_contacts']=contacts(r)
 dump('Migration_Gripper_Replay.json',out);r.Save(str(ROOT/'Group14_3Robot_Repaired.rdk'),station(r));r.Disconnect()
print(out,flush=True)
