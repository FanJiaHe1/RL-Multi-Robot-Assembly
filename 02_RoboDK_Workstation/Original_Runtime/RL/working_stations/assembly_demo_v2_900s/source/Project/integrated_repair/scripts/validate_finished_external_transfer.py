"""External transport of the native CAD assembly. Internal fit/fastening unverified."""
from repair_common import *
from collision_validator import apply_map,contacts,official_joint_test,official_linear_test
from scoped_collision_map import ScopedCollisionMap
import traceback
r=connect();r.Render(False);r.TIMEOUT=180;r.COM.settimeout(180)
rb=item(r,'RA2_FR5');tool=item(r,'RA2_ActualCAD_Gripping_TCP_CANDIDATE');tcp=tool.PoseTool();fixture=item(r,'Central_Fixture_Product_Datum');carrier=item(r,'Conveyor_Output_CarrierPlate_CONCEPT');base=item(r,'Base Plat');adapter=item(r,'Adapter Platform');grasp_part=item(r,'Worm Gear')
spec=read('Final_CAD_Poses.json');names=[p['name'] for p in spec];slides=[item(r,'RA2_Gripper_CAD_Slide_'+str(i)) for i in range(1,5)]
saved={n:{'parent':item(r,n).Parent().Name(),'pose':item(r,n).Pose().rows} for n in names};home=rb.Joints().list();slide0=[o.Joints().list() for o in slides]
root=r.Item('Finished_Product_Transport_CAD_Test_Frame',ITEM_TYPE_FRAME)
if not root.Valid():root=r.AddFrame('Finished_Product_Transport_CAD_Test_Frame',station(r))
root.setVisible(False);root.setParent(station(r));root.setPose(fixture.PoseAbs())
result={'status':'IN_PROGRESS','scope':'EXTERNAL PATH ONLY. Nine native CAD groups treated as preassembled; internal CAD contacts preserved in report, fastening/force/total payload not certified','motions':[],'internal_contacts':[]}
def record():dump('Finished_Product_External_Transfer.json',result)
def J(label,W=None,q=None):
 old=rb.Joints().list()
 if q is None:
  raw=np.array(rb.SolveIK_All(invH(rb.PoseAbs())*W,tcp,eye(4)).rows);lo,hi,_=rb.JointLimits()
  candidates=[] if not raw.size else [v[:6] for v in raw.T if np.all(v[:6]>=lo.list()) and np.all(v[:6]<=hi.list())]
  q=next((v.tolist() for v in sorted(candidates,key=lambda v:np.linalg.norm(v-old)) if official_joint_test(rb,old,v.tolist())==0),None)
  assert q is not None,(label,'No collision-free joint path')
 else:assert official_joint_test(rb,old,q)==0,(label,'Joint path failed')
 rb.MoveJ(q);assert not contacts(r),(label,contacts(r));result['motions'].append({'label':label,'kind':'MoveJ','q0':old,'q1':q,'step_deg':2,'result':0});record();print('EXECUTED',label,flush=True)
def L(label,W):
 q=rb.Joints().list();target=invH(rb.PoseAbs())*W;rc=official_linear_test(rb,q,target);assert rc==0,(label,'Linear path failed',rc)
 rb.MoveL(target);pairs=contacts(r);assert not pairs,(label,pairs);result['motions'].append({'label':label,'kind':'MoveL','target_world':W.rows,'step_mm':5,'result':0});record();print('EXECUTED',label,flush=True)
def grip(q):
 for o in slides:o.setJoints([float(q)])
 update(r)
exceptions=[('Base Plat','Fixture_Carrier_CONCEPT',0,0)]
try:
 with ScopedCollisionMap(r,[],'Output_CAD_Setup',movable_objects=names+[root.Name()]):
  for p in spec:o=item(r,p['name']);o.setParent(root);o.setPose(Mat(p['pose']))
  update(r);raw=contacts(r);baseline=[p for p in raw if p[0] in names and p[1] in names]
  unexpected=[p for p in raw if p not in baseline and set(p[:2])!={'Base Plat','Fixture_Carrier_CONCEPT'}];assert not unexpected,unexpected
  result['internal_contacts']=baseline;record();print('INTERNAL_CONTACT_BASELINE',len(baseline),flush=True)
 def scope(label,axes):return ScopedCollisionMap(r,axes,label,exceptions,movable_objects=[root.Name()] if label=='Output_Carry_And_Place' else [],baseline_contacts=baseline)
 W=Mat(next(c['tcp_world'] for c in read('Finished_Product_Grasp_Diagnosis.json')['candidates'] if c.get('grasped_component')=='Adapter Platform' and not c.get('open_tool_product_contacts')))
 # Exact mesh/contact diagnosis: at this height the pads first contact the
 # 163 mm outer plate of Worm Gear (world Z887..893), before Adapter.
 # Stop at that first contact; do not continue closing into the lower frame and backing-plate envelope.
 ab=adapter.setParam('BoundingBox');W[2,3]=ab['max'][2]
 result['grasp_height_refinement']={'tcp_z_mm':W[2,3],'basis':'Contact-onset diagnostic plus native mesh outer faces X1918.5/2081.5, Z887..893 mm; prior failures preserved','grasp_component':'Worm Gear outer plate edges'};record()
 app=transl(0,0,180)*W;rb.setPoseTool(tool);rb.setPoseFrame(rb.Parent());rb.setSpeed(100,30,200,60)
 with scope('Output_Approach',['RA2_FR5']):J('Finished_Pick_Approach',W=app);L('Finished_Pick_Align',W)
 with scope('Output_Grip',[o.Name() for o in slides]):
  def hits(q):
   grip(q);return [[n,o.Name()] for n in names for o in slides if r.Collision(item(r,n),o)]
  assert not hits(84.4),'Open tool contact';clear=84.4;touch=67.;assert hits(touch),'No first edge contact in tested stroke'
  for _ in range(12):
   mid=(clear+touch)/2
   if hits(mid):touch=mid
   else:clear=mid
  grip(touch-.005);pairs=contacts(r);pads={slides[0].Name(),slides[3].Name()}
  assert pairs and all('Worm Gear' in p[:2] and any(n in p[:2] for n in pads) for p in pairs),('Unexpected finished-grip contact',pairs)
  assert {n for p in pairs for n in p[:2] if n in pads}==pads
  result['grip_q_mm']=touch-.005;result['grip_contacts']=pairs;result['contact_bracket_mm']=[touch,clear];record()
  # Check the synchronized closing motion at 0.5 mm or less, including all
  # external pairs. Only the final documented pad/edge contact is accepted.
  for qg in np.linspace(84.4,touch-.005,int(np.ceil((84.4-touch+.005)/.5))+1):
   grip(float(qg));pp=contacts(r)
   assert all('Worm Gear' in p[:2] and any(n in p[:2] for n in pads) for p in pp),('Closure interference',qg,pp)
  result['gripper_closure_step_mm']=.5;record()
  for n in pads:exceptions.append(('Worm Gear',n,0,1))
 r.Save(str(ROOT/'data/FR5_Finished_Grasp_Confirmed.rdk'),station(r));result['grasp_checkpoint_saved']=True;record()
 held=invH(rb.PoseAbs()*rb.SolveFK(rb.Joints())*tcp)*root.PoseAbs();root.setParentStatic(tool)
 cb=carrier.setParam('BoundingBox');ctr=(np.array(cb['min'])+cb['max'])/2;goal=transl(float(ctr[0]),float(ctr[1]),float(cb['max'][2]));place=goal*invH(held);out_app=transl(0,0,180)*place
 with scope('Output_Carry_And_Place',['RA2_FR5']):
  L('Finished_Lift',app);assert base.setParam('BoundingBox')['min'][2]>780.1
  r.setCollisionActivePair(1,base,item(r,'Fixture_Carrier_CONCEPT'));exceptions.remove(('Base Plat','Fixture_Carrier_CONCEPT',0,0))
  J('Finished_Carry_To_Output',W=out_app)
  r.setCollisionActivePair(0,base,carrier);exceptions.append(('Base Plat',carrier.Name(),0,0))
  L('Finished_Place_On_Output',place)
  result['placed_datum_error']=float(np.max(abs(np.array(root.PoseAbs().rows)-np.array(goal.rows))));assert result['placed_datum_error']<.001
  root.setParentStatic(carrier);result['output_parent']=root.Parent().Name();record()
 with scope('Output_Release',[o.Name() for o in slides]):
  grip(84.4);assert all(r.Collision(item(r,n),o)==0 for n in names for o in slides)
 exceptions[:]=[p for p in exceptions if p[0]!='Worm Gear']
 with scope('Output_Retreat',['RA2_FR5']):L('Finished_Release_Retract',out_app);J('Finished_Return_Home',q=home)
 result['final_component_relation_error']=max(float(np.max(abs(np.array(item(r,p['name']).Pose().rows)-p['pose']))) for p in spec);assert result['final_component_relation_error']<.001
 result['status']='EXTERNAL_TRANSPORT_PASS_CONDITIONAL_INTERNAL_CONTACTS_UNVERIFIED';record()
 r.Save(str(ROOT/'data/FR5_Finished_External_Transfer_Completed.rdk'),station(r));print('OUTPUT_EXTERNAL_TRANSFER_SAVED',flush=True)
except Exception as e:result['status']='FAILED_OR_BLOCKED';result['error']=str(e);record();traceback.print_exc()
finally:
 # Geometric reset only, not a reverse robot trajectory.
 for n,s in saved.items():o=item(r,n);o.setParent(item(r,s['parent']));o.setPose(Mat(s['pose']))
 rb.setJoints(home)
 for o,q in zip(slides,slide0):o.setJoints(q)
 root.setParent(station(r));root.setPose(fixture.PoseAbs());apply_map(r);result['reset_contacts']=contacts(r)
 r.Save(str(ROOT/'Group14_3Robot_Repaired.rdk'),station(r));record();r.Disconnect();print('OUTPUT_RESULT',result['status'],result.get('error'),flush=True)
