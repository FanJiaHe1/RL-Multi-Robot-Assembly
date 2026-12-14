from repair_common import *
from scoped_collision_map import ScopedCollisionMap
from collision_validator import contacts,apply_map
r=connect();r.Render(False);r.TIMEOUT=180;r.COM.settimeout(180)
rb=item(r,'RA2_FR5');tool=item(r,'RA2_ActualCAD_Gripping_TCP_CANDIDATE');tcp=tool.PoseTool();spec=read('Final_CAD_Poses.json');names=[p['name'] for p in spec]
root=item(r,'Finished_Product_Transport_CAD_Test_Frame');fixture=item(r,'Central_Fixture_Product_Datum');slides=[item(r,'RA2_Gripper_CAD_Slide_'+str(i)) for i in range(1,5)]
old={n:(item(r,n).Parent().Name(),item(r,n).Pose().rows) for n in names};q0=rb.Joints().list();s0=[o.Joints().list() for o in slides]
rows=[]
try:
 with ScopedCollisionMap(r,['RA2_FR5']+[o.Name() for o in slides],'Finished_Contact_Onset_Diagnostic',movable_objects=names+[root.Name()]):
  try:
   for p in spec:o=item(r,p['name']);o.setParent(root);o.setPose(Mat(p['pose']))
   root.setParent(station(r));root.setPose(fixture.PoseAbs())
   W=transl(2000,-31,887)*rotz(pi/2)*rotx(pi)
   seed=read('Finished_Product_External_Transfer.json')['motions'][0]['q1']
   q=rb.SolveIK(invH(rb.PoseAbs())*W,seed,tcp,eye(4));assert len(q.list())==6;rb.setJoints(q)
   for name in ['Adapter Platform','Worm Gear']:
    obj=item(r,name);points,_=obj.GetPoints(FEATURE_OBJECT_MESH,0);a=np.asarray(points)[:,:3];T=np.asarray(obj.PoseAbs().rows);world=a@T[:3,:3].T+T[:3,3];np.save(ROOT/'data'/('Finished_'+name.replace(' ','_')+'_world_mesh.npy'),world)
   for value in [72,70,68,67,66.5,65]:
    for o in slides:o.setJoints([value])
    update(r)
    row={'q_mm':value,'tcp_error':float(np.max(abs(np.array((rb.PoseAbs()*rb.SolveFK(rb.Joints())*tcp).rows)-np.array(W.rows)))),'bounds':{n:item(r,n).setParam('BoundingBox') for n in ['Adapter Platform','Worm Gear',slides[0].Name(),slides[3].Name()]},'direct_contacts':[[n,o.Name()] for n in names for o in slides if r.Collision(item(r,n),o)]}
    update(r);row['after_second_update_contacts']=[[n,o.Name()] for n in names for o in slides if r.Collision(item(r,n),o)]
    rows.append(row);dump('Finished_Contact_Onset_Diagnostic.json',rows);print(json.dumps(row,ensure_ascii=False),flush=True)
  finally:
   for n,(parent,pose) in old.items():o=item(r,n);o.setParent(item(r,parent));o.setPose(Mat(pose))
   rb.setJoints(q0)
   for o,q in zip(slides,s0):o.setJoints(q)
   update(r)
finally:
 apply_map(r);r.Save(str(ROOT/'Group14_3Robot_Repaired.rdk'),station(r));r.Disconnect()
