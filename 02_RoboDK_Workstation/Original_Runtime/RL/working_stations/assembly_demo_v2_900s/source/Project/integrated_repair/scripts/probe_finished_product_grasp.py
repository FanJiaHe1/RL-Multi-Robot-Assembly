"""Static grasp diagnosis using native final CAD poses, not an assembly animation."""
from repair_common import *
from collision_validator import apply_map,contacts
from scoped_collision_map import ScopedCollisionMap
import traceback
r=connect();r.Render(False);r.TIMEOUT=180;r.COM.settimeout(180)
rb=item(r,'RA2_FR5');tcp=item(r,'RA2_ActualCAD_Gripping_TCP_CANDIDATE');fixture=item(r,'Central_Fixture_Product_Datum')
parts=read('Final_CAD_Poses.json');saved={p['name']:{'parent':item(r,p['name']).Parent().Name(),'pose':item(r,p['name']).Pose().rows} for p in parts}
q0=rb.Joints().list();slides=[item(r,'RA2_Gripper_CAD_Slide_'+str(i)) for i in range(1,5)];qs0=[x.Joints().list() for x in slides]
result={'status':'IN_PROGRESS','scope':'Final CAD configuration set explicitly for static grasp diagnosis; not an executed assembly cycle or output path','payload':'Finished mass/COG unknown','candidates':[]}
def record():dump('Finished_Product_Grasp_Diagnosis.json',result)
scope=ScopedCollisionMap(r,['RA2_FR5'],'Finished_Product_Static_Grasp_Probe',movable_objects=[p['name'] for p in parts]);scope.__enter__()
try:
 for p in parts:o=item(r,p['name']);o.setParent(fixture);o.setPose(Mat(p['pose']))
 for o in slides:o.setJoints([84.4])
 update(r);result['final_cad_relation_error']=max(float(np.max(abs(np.array(item(r,p['name']).Pose().rows)-p['pose']))) for p in parts)
 result['full_scene_contacts_at_final_CAD_setup']=contacts(r)
 print('FINAL_CAD_SETUP',flush=True);record()
 # Only static candidate poses are evaluated here. No interpolated path is inferred.
 for offset in [0]:
  for yaw in [0]:
   W=transl(2000,0,792)*rotz(yaw)*transl(offset,0,0)*rotx(pi)
   raw=np.array(rb.SolveIK_All(invH(rb.PoseAbs())*W,tcp.PoseTool(),eye(4)).rows)
   row={'tcp_world':W.rows,'offset_mm':offset,'yaw_deg':yaw*180/pi,'reachable':False};result['candidates'].append(row)
   if not raw.size:record();continue
   lo,hi,_=rb.JointLimits();valid=[q[:6] for q in raw.T if np.all(q[:6]>=lo.list()) and np.all(q[:6]<=hi.list())]
   if not valid:record();continue
   q=min(valid,key=lambda q:np.linalg.norm(q-q0));rb.setJoints(q.tolist());update(r);row['reachable']=True;row['q']=q.tolist()
   hits=[]
   for p in parts:
    for o in [tcp,*slides]:
     if r.Collision(item(r,p['name']),o):hits.append([p['name'],o.Name()])
   row['open_tool_product_contacts']=hits;record();print('GRASP_CANDIDATE',offset,row['yaw_deg'],hits,flush=True)
   if not hits:
    row['result']='STATIC_OPEN_TOOL_CLEAR_ONLY; two-sided grip and transport not yet proved'
    record();break
  if result['candidates'][-1].get('result'):break
 if not any(c.get('result') for c in result['candidates']):
  # Final assembly can obstruct a base-level grasp. Probe the existing adapter
  # frame's 188 mm outer faces, clear of the 163 mm upper gear assembly.
  p=item(r,'Adapter Platform');b=p.setParam('BoundingBox');ctr=(np.array(b['min'])+b['max'])/2
  W=transl(float(ctr[0]),float(ctr[1]),float(b['min'][2]+12))*rotz(pi/2)*rotx(pi)
  raw=np.array(rb.SolveIK_All(invH(rb.PoseAbs())*W,tcp.PoseTool(),eye(4)).rows)
  row={'grasped_component':'Adapter Platform','tcp_world':W.rows,'yaw_deg':90,'reachable':False,'scope':'Requires completed fastening between frame and rest of product'};result['candidates'].append(row)
  if raw.size:
   lo,hi,_=rb.JointLimits();valid=[q[:6] for q in raw.T if np.all(q[:6]>=lo.list()) and np.all(q[:6]<=hi.list())]
   if valid:
    q=min(valid,key=lambda q:np.linalg.norm(q-q0));rb.setJoints(q.tolist());update(r);row['reachable']=True;row['q']=q.tolist()
    hits=[[p['name'],o.Name()] for p in parts for o in [tcp,*slides] if r.Collision(item(r,p['name']),o)]
    row['open_tool_product_contacts']=hits
    if not hits:row['result']='STATIC_OPEN_TOOL_CLEAR_ONLY; two-sided grip and transport not yet proved'
  record();print('ADAPTER_GRASP_CANDIDATE',row,flush=True)
 result['status']='CANDIDATE_FOUND_NOT_TRANSFER_VALIDATED' if any(c.get('result') for c in result['candidates']) else 'BLOCKED_TESTED_GRASP_CANDIDATES'
 record()
except Exception as e:result['status']='ERROR';result['error']=str(e);record();traceback.print_exc()
finally:
 for n,s in saved.items():o=item(r,n);o.setParent(item(r,s['parent']));o.setPose(Mat(s['pose']))
 rb.setJoints(q0)
 for o,q in zip(slides,qs0):o.setJoints(q)
 update(r);result['restored_pose_error']=max(float(np.max(abs(np.array(item(r,n).Pose().rows)-s['pose']))) for n,s in saved.items())
 scope.__exit__(None,None,None);result['restored_scene_contacts']=contacts(r);r.Save(str(ROOT/'Group14_3Robot_Repaired.rdk'),station(r));record();r.Disconnect();print('GRASP_DIAGNOSIS_SAVED',result['status'],flush=True)
