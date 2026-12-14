from repair_common import *
from collision_validator import apply_map,contacts
from scoped_collision_map import ScopedCollisionMap
import traceback
r=connect();r.Render(False);r.TIMEOUT=180;r.COM.settimeout(180)
rb=item(r,'RA1_PiPER');mount=item(r,'RA1_Gripper_Flange_Mount_CONCEPT');grip=item(r,'RA1_RobotiQ_2F85_Mechanism')
tools=[o for o in rb.Childs() if o.Type()==ITEM_TYPE_TOOL]
print('TOOLS',[(o.Name(),o.PoseTool().rows) for o in tools],flush=True)
tcp=next(o for o in tools if abs(o.PoseTool().Pos()[2]-190)<.01)
before={'mount':mount.Pose().rows,'tcp':tcp.PoseTool().rows,'joints':rb.Joints().list(),'gripper_q':grip.Joints().list()}
result={'status':'INSPECTING','before':before,'tests':[],'scope':'CAD flange attachment only; bolt pattern, mounting adapter and real TCP calibration require mechanical verification'}
r.Save(str(ROOT/'data/Checkpoint_Before_RA1_Gripper_Connection.rdk'),station(r));dump('RA1_Gripper_Connection_Repair.json',result)
try:
 assert mount.Parent()==rb and grip.Parent()==mount
 mount.setPose(eye(4));tcp.setPoseTool(transl(0,0,150));rb.setPoseTool(tcp)
 apply_map(r);pairs=contacts(r);result['direct_mount_contacts']=pairs
 if pairs:raise RuntimeError(('Direct flange mount produces contacts',pairs))
 flange=rb.PoseAbs()*rb.SolveFK(rb.Joints());rel=invH(flange)*grip.PoseAbs()
 result['flange_to_gripper_base']=rel.rows;assert np.max(abs(np.array(rel.rows)-np.eye(4)))<.001
 r.Save(str(ROOT/'Group14_3Robot_Repaired.rdk'),station(r));result['status']='CONNECTED_SAVED';dump('RA1_Gripper_Connection_Repair.json',result);print('CONNECTED_SAVED',flush=True)
 with ScopedCollisionMap(r,['RA1_PiPER'],'RA1_Connected_Follow'):
  q0=rb.Joints().list();q=q0.copy();q[0]+=2
  rc=rb.MoveJ_Test(q0,q,2);rb.setJoints(q0);assert rc==0
  rb.MoveJ(q);update(r)
  err=float(np.max(abs(np.array((invH(rb.PoseAbs()*rb.SolveFK(rb.Joints()))*grip.PoseAbs()).rows)-np.eye(4))))
  result['tests'].append({'name':'actual_robot_follow_2deg','path_result':rc,'relative_matrix_error':err});assert err<.001
  rc=rb.MoveJ_Test(q,q0,2);rb.setJoints(q);assert rc==0;rb.MoveJ(q0)
 with ScopedCollisionMap(r,['RA1_RobotiQ_2F85_Mechanism'],'RA1_Connected_Open_Close'):
  for target in [0,85]:
   q0=grip.Joints().list();rc=grip.MoveJ_Test(q0,[target],5);grip.setJoints(q0)
   result['tests'].append({'name':'gripper_move','target_mm':target,'test_result':rc});assert rc==0
   grip.MoveJ([target]);update(r)
 result['final_contacts']=contacts(r);assert not result['final_contacts']
 result['status']='CONNECTED_FOLLOW_OPEN_CLOSE_PASS';r.Save(str(ROOT/'Group14_3Robot_Repaired.rdk'),station(r))
except Exception as e:
 result['error']=str(e);traceback.print_exc()
 if result['status']=='INSPECTING':mount.setPose(Mat(before['mount']));tcp.setPoseTool(Mat(before['tcp']));result['status']='DIRECT_MOUNT_BLOCKED_RESTORED'
finally:
 rb.setJoints(before['joints']);grip.setJoints(before['gripper_q']);apply_map(r)
 r.Save(str(ROOT/'Group14_3Robot_Repaired.rdk'),station(r));dump('RA1_Gripper_Connection_Repair.json',result);print(result['status'],result.get('error'),flush=True);r.Disconnect()
