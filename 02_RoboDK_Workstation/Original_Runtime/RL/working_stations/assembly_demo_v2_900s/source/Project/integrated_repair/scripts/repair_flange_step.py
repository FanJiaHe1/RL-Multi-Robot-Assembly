from repair_common import *
r=connect();r.Render(False);s=station(r);step=int(sys.argv[1]);tool=item(r,'RA2_ActualCAD_Gripping_TCP_CANDIDATE');fr=item(r,'RA2_FR5')
mount=rotz(pi/4)*transl(75,0,27.75);delta=mount*transl(0,0,-80)
def mark(n):r.setParam('FLANGE_REPAIR_STEP',str(n))
status=int(float(r.getParam('FLANGE_REPAIR_STEP') or 0))
print('BEGIN',step,'CURRENT',status,flush=True)
if step==1:
 assert status==0,'Geometry transform must not be applied twice'
 dump('Flange_Pre_Repair.json',{'tcp':tool.PoseTool().rows,'root_pose':item(r,'RA2_Gripper_ActualCAD_Flange_Offset_CONCEPT').Pose().rows,'bbox':tool.setParam('BoundingBox')})
 tool.setGeometryPose(delta,True);mark(1)
elif step==2:
 assert status==1
 tool.setPoseTool(mount*transl(0,0,105));print('TCP_SET',flush=True)
 item(r,'RA2_Gripper_ActualCAD_Flange_Offset_CONCEPT').setPose(delta);print('ROOT_SET',flush=True);mark(2)
elif step==3:
 assert status==2
 assert not r.Item('RA2_FR5_Adapter_Concept',ITEM_TYPE_OBJECT).Valid()
 adapter=shape(r,'RA2_FR5_Adapter_Concept',np.load(ROOT/'cad/RA2_FR5_Adapter_Concept.npy'),fr,(.2,.6,.75,1));adapter.setPose(eye(4));print('ADAPTER_ADDED',flush=True)
 frame=r.AddFrame('RA2_Gripper_Native_Mount_Plane',fr);frame.setPose(mount*transl(-75,0,-15.75));frame.setVisible(False)
 dump('Flange_TCP_Repair.json',{'tcp_before':read('Flange_Pre_Repair.json')['tcp'],'tcp_after':tool.PoseTool().rows,'native_to_flange':mount.rows,'old_mesh_to_new_mesh':delta.rows,'mount_plane_in_flange':frame.Pose().rows,'mount_plane_world':frame.PoseAbs().rows,'adapter':read('RA2_Adapter_Design.json'),'TCP_status':'CAD candidate; physical calibration unverified'})
 mark(3)
else:raise ValueError(step)
r.Save(str(ROOT/('data/Flange_Step_'+str(step)+'.rdk')),s)
if step==3:r.Save(str(ROOT/'Group14_3Robot_Repaired.rdk'),s)
print('SAVED_STEP',step,'TCP',tool.PoseTool().Pos(),flush=True);r.Disconnect()
