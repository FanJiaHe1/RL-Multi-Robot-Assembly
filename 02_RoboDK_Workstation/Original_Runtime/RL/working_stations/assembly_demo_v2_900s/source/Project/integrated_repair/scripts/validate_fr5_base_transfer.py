"""Actual offline FR5 base transfer. Conditional geometry evidence, not grip-force approval."""
from repair_common import *
from collision_validator import apply_map,official_joint_test,official_linear_test,bounds
from scoped_collision_map import ScopedCollisionMap
import traceback
from contextlib import nullcontext
r=connect();r.Render(False);r.TIMEOUT=180;r.COM.settimeout(180)
homes=read('Safe_Home_Probe.json')['selected'];assert homes,'No collision-checked home set'
rb=item(r,'RA2_FR5');tool=item(r,'RA2_ActualCAD_Gripping_TCP_CANDIDATE');part=item(r,'Base Plat');belt=item(r,'Conveyor_A_Infeed');fixture=item(r,'Central_Fixture_Product_Datum');support=item(r,'Fixture_Carrier_CONCEPT');tcp=tool.PoseTool()
slides=[item(r,'RA2_Gripper_CAD_Slide_'+str(i)) for i in range(1,5)]
before={'parent':part.Parent().Name(),'pose':part.Pose().rows,'belt':belt.Joints().list(),'robot':rb.Joints().list(),'slides':[o.Joints().list() for o in slides]}
result={'status':'IN_PROGRESS','scope':'Right-side FR5, actual native MoveJ/MoveL execution; CAD grip contact and rigid carry only. Force/COG/dynamic load not certified','motions':[],'contact_exceptions':[],'waypoints':[]}
dump('FR5_Base_Transfer_After_Repair.json',result)
active_exceptions=[]
phase_active=False
def record():dump('FR5_Base_Transfer_After_Repair.json',result)
def grip(q):
 for o in slides:o.setJoints([float(q)])
 update(r)
def absolute_tcp():return rb.PoseAbs()*rb.SolveFK(rb.Joints())*tcp
def solutions(W):
 raw=np.array(rb.SolveIK_All(invH(rb.PoseAbs())*W,tcp,eye(4)).rows)
 if raw.size==0:return []
 lo,hi,_=rb.JointLimits();qs=[q[:6] for q in raw.T if len(q)>=6 and np.all(q[:6]>=lo.list()) and np.all(q[:6]<=hi.list())]
 return sorted(qs,key=lambda q:np.linalg.norm(q-np.array(rb.Joints().list())))
def J(label,q):
 print('START',label,flush=True)
 with (nullcontext() if phase_active else ScopedCollisionMap(r,['RA2_FR5'],'FR5_'+label,active_exceptions)):
  q0=rb.Joints().list();rc=official_joint_test(rb,q0,q.tolist());result['motions'].append({'label':label,'kind':'MoveJ','q0':q0,'q1':q.tolist(),'step_deg':2,'test_result':rc});record()
  assert rc==0,(label,'MoveJ_Test',rc)
  rb.MoveJ(q.tolist());pairs=contacts(r);assert not pairs,(label,pairs);result['waypoints'].append({'label':label,'q':rb.Joints().list(),'tcp_world':absolute_tcp().rows});record();print('EXECUTED',label,flush=True)
def L(label,W):
 print('START',label,flush=True)
 with (nullcontext() if phase_active else ScopedCollisionMap(r,['RA2_FR5'],'FR5_'+label,active_exceptions)):
  relative=invH(rb.PoseAbs())*W;q0=rb.Joints().list();rc=official_linear_test(rb,q0,relative)
  result['motions'].append({'label':label,'kind':'MoveL','q0':q0,'target_world':W.rows,'step_mm':5,'test_result':rc});record();assert rc==0,(label,'MoveL_Test',rc)
  rb.MoveL(relative);pairs=contacts(r);assert not pairs,(label,pairs)
  result['waypoints'].append({'label':label,'q':rb.Joints().list(),'tcp_world':absolute_tcp().rows});record();print('EXECUTED',label,flush=True)
try:
 apply_map(r)
 for n,q in homes.items():item(r,n).setJoints(q)
 grip(84.4);rb.setPoseTool(tool);rb.setPoseFrame(rb.Parent());rb.setSpeed(100,30,200,60)
 assert not contacts(r),'Initial scene is not clear'
 assert part.Parent().Name()=='Infeed_A_C1','Base must start on the right infeed'
 initial_world=part.PoseAbs();q0=belt.Joints().list()
 with ScopedCollisionMap(r,['Conveyor_A_Infeed'],'FR5_Base_Infeed'):
  rc=belt.MoveJ_Test(q0,[130],5);belt.setJoints(q0)
  result['conveyor_test']={'from_mm':q0[0],'to_mm':130,'sample_mm':5,'collision_result':rc};record();assert rc==0,('CONVEYOR_COLLISION',rc)
  belt.setSpeedJoints(100);belt.MoveJ([130]);update(r)
 expected=transl(-(130-q0[0]),0,0)*initial_world;transport_error=float(np.max(abs(np.array(part.PoseAbs().rows)-np.array(expected.rows))))
 result['conveyor_test']['rigid_world_follow_error']=transport_error;assert transport_error<.001
 b=part.setParam('BoundingBox');center=(np.array(b['min'])+b['max'])/2;chosen=None
 with ScopedCollisionMap(r,['RA2_FR5'],'FR5_Pick_Candidates'):
  phase_active=True
  for yaw in [0,pi/2,pi,3*pi/2]:
   pick=transl(float(center[0]),float(center[1]),float(b['min'][2]+12))*rotz(yaw)*rotx(pi);app=transl(0,0,120)*pick
   for q in solutions(app):
    if official_joint_test(rb,rb.Joints().list(),q.tolist())==0 and official_linear_test(rb,q.tolist(),invH(rb.PoseAbs())*pick)==0:chosen=(pick,app,q);break
   if chosen:break
  assert chosen,'NO_CLEAR_REACHABLE_PICK_APPROACH'
  pick,app,q=chosen;J('Pick_Approach',q);L('Pick_Align',pick)
 phase_active=False
 def pad_hits(q):
  grip(q);return [i+1 for i,o in enumerate(slides) if r.Collision(part,o)>0]
 assert not pad_hits(84.4),'OPEN_GRIPPER_ALREADY_CONTACTS_BASE'
 clear=84.4;touch=80.;assert pad_hits(touch),'No pad contact within expected CAD gap'
 for _ in range(9):
  mid=(clear+touch)/2
  if pad_hits(mid):touch=mid
  else:clear=mid
 grip(touch-.005);pairs=contacts(r);result['first_contact_q_mm']=touch-.005;result['first_contact_pairs']=pairs;record()
 assert pairs and all('Base Plat' in c[:2] and any(o.Name() in c[:2] for o in [slides[0],slides[3]]) for c in pairs),('NON_PAD_CONTACT',pairs)
 contact_slides={n for row in pairs for n in row[:2] if n.startswith('RA2_Gripper_CAD_Slide_')};assert len(contact_slides)==2,('ONE_SIDED_CONTACT',pairs)
 for name in contact_slides:r.setCollisionActivePair(0,part,item(r,name),0,1)
 active_exceptions.extend(('Base Plat',name,0,1) for name in contact_slides)
 result['contact_exceptions']=[{'pair':['Base Plat',n],'link':1,'reason':'Measured two-sided CAD pad contact; force unverified'} for n in contact_slides]
 held=invH(pick)*part.PoseAbs();part.setParentStatic(tool);result['attached_parent']=part.Parent().Name();record()
 active_exceptions.append(('Base Plat','Conveyor_A_Infeed',0,0))
 L('Lift_From_Belt',app)
 assert part.setParam('BoundingBox')['min'][2]>750.1
 r.setCollisionActivePair(1,part,belt,0,0)
 active_exceptions.remove(('Base Plat','Conveyor_A_Infeed',0,0))
 final=next(x for x in read('Final_CAD_Poses.json') if x['name']=='Base Plat');final_world=fixture.PoseAbs()*Mat(final['pose']);place=final_world*invH(held);place_app=transl(0,0,120)*place
 with ScopedCollisionMap(r,['RA2_FR5'],'FR5_Carry_Candidates',active_exceptions):
  qs=solutions(place_app);chosen_q=next((q for q in qs if official_joint_test(rb,rb.Joints().list(),q.tolist())==0),None);assert chosen_q is not None,'NO_CLEAR_CARRY_TRANSFER'
 J('Carry_Above_Worktable',chosen_q);r.setCollisionActivePair(0,part,support)
 active_exceptions.append(('Base Plat',support.Name(),0,0))
 L('Place_On_Fixture',place);part.setParentStatic(fixture)
 error=float(np.max(abs(np.array(part.Pose().rows)-np.array(final['pose']))));result['final_cad_matrix_error']=error;assert error<.001
 grip(84.4)
 for name in contact_slides:r.setCollisionActivePair(1,part,item(r,name),0,1)
 active_exceptions[:]=[x for x in active_exceptions if x[1] not in contact_slides]
 with ScopedCollisionMap(r,['RA2_FR5'],'FR5_Release_And_Return',active_exceptions):
  phase_active=True
  L('Release_Retract',place_app);J('Return_Safe_Home',np.array(homes['RA2_FR5']))
 phase_active=False
 result['status']='GEOMETRIC_BASE_TRANSFER_PASS_CONDITIONAL';result['final_parent']=part.Parent().Name();result['unresolved']='Grasp force, bolt/cable mass, COG and dynamic payload; no full product assembly claimed'
 r.Save(str(ROOT/'data/FR5_Base_Transfer_Completed.rdk'),station(r));capture(r,'FR5_Base_Transfer_Completed.png');record()
except Exception as ex:
 result['status']='FAILED_OR_BLOCKED';result['error']=str(ex);record();traceback.print_exc()
finally:
 # Explicit geometric scene reset; not claimed as an executable robot trajectory.
 part.setParent(item(r,before['parent']));part.setPose(Mat(before['pose']));belt.setJoints(before['belt'])
 for n,q in homes.items():item(r,n).setJoints(q)
 grip(84.4);apply_map(r);r.Save(str(ROOT/'Group14_3Robot_Repaired.rdk'),station(r));record();print('FR5_BASE_RESULT',result['status'],result.get('error'),flush=True);r.Disconnect()
