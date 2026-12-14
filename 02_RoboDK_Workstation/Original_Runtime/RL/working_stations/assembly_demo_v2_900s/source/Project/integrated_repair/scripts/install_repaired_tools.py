from repair_common import *
r=connect();r.TIMEOUT=30;r.COM.settimeout(30);r.Render(False);print('CONNECTED_RENDER_OFF',flush=True);s=station(r);fr=item(r,'RA2_FR5');tool=item(r,'RA2_ActualCAD_Gripping_TCP_CANDIDATE')
assert not r.Item('RA2_FR5_Adapter_Concept',ITEM_TYPE_OBJECT).Valid(),'Already installed'
before=tool.PoseTool().rows
mount=rotz(pi/4)*transl(75,0,27.75);delta=mount*transl(0,0,-80)
print('APPLY_TOOL_GEOMETRY',flush=True)
tool.setGeometryPose(delta,True)
print('SET_TCP',flush=True)
tool.setPoseTool(mount*transl(0,0,105));print('TCP_SET',flush=True)
gripper_root=item(r,'RA2_Gripper_ActualCAD_Flange_Offset_CONCEPT');print('ROOT_FOUND',flush=True)
gripper_root.setPose(delta);print('ROOT_TRANSFORMED',flush=True)
print('ADD_ADAPTER',flush=True)
adapter=shape(r,'RA2_FR5_Adapter_Concept',np.load(ROOT/'cad/RA2_FR5_Adapter_Concept.npy'),fr,(.2,.6,.75,1))
adapter.setPose(eye(4))
print('ADAPTER_ADDED',flush=True)
mountframe=r.AddFrame('RA2_Gripper_Native_Mount_Plane',fr);mountframe.setPose(mount*transl(-75,0,-15.75));mountframe.setVisible(False)
dump('Flange_TCP_Repair.json',{'tcp_before':before,'tcp_after':tool.PoseTool().rows,'native_to_flange':mount.rows,'old_mesh_to_new_mesh':delta.rows,'mount_plane_world':mountframe.PoseAbs().rows,'mount_plane_in_flange':mountframe.Pose().rows,'adapter_thickness_mm':12,'gripper_native_mount_center_mm':[-75,0,-15.75],'robot_mount_PCD_mm':50,'gripper_mount_PCD_mm':38,'mount_holes_angular_offset_deg':45,'TCP_status':'CAD-derived candidate, not calibrated with physical robot','adapter':read('RA2_Adapter_Design.json')})
r.Save(str(ROOT/'data/Checkpoint_After_Flange_Repair.rdk'),s);print('FLANGE_CHECKPOINT_SAVED',flush=True)
# Replace only the old single H3 bit, preserved in complete backups. No product/screw removed.
item(r,'RA3_Hex3_Bit_CONCEPT').Delete()
print('RA3_REPLACE_SINGLE_BIT',flush=True)
axis=item(r,'RA3_Independent_Spindle_Animation');axis.setName('Screwdriver_Axis');axis.setPose(eye(4));axis.setVisible(False)
tcp=item(r,'RA3_Driver_TCP_CANDIDATE');tcp.setName('Screwdriver_TCP');tcp.setPoseTool(transl(0,0,333.78177643));print('RA3_TCP_SET',flush=True)
def ring(af,inner,z0,z1,n=6):
 a=np.arange(n)*2*pi/n+pi/6;radius=af/(2*math.cos(pi/n));out=np.column_stack([radius*np.cos(a),radius*np.sin(a)])
 ins=np.zeros((n,2)) if not inner else out*(inner/af);tri=[]
 for j in range(n):
  k=(j+1)%n;O=np.r_[out[j],z0];P=np.r_[out[k],z0];Q=np.r_[out[k],z1];V=np.r_[out[j],z1];A=np.r_[ins[j],z0];B=np.r_[ins[k],z0];C=np.r_[ins[k],z1];D=np.r_[ins[j],z1]
  tri.extend([O,P,Q,O,Q,V,A,D,C,A,C,B,O,A,B,O,B,P,V,Q,C,V,C,D])
 return np.array(tri)
shaft=shape(r,'H3_Central_Shaft_CONCEPT',ring(3,0,283.78177643,333.78177643),axis,(.9,.7,.16,1))
for mode,af,inner,z0,z1,stroke in [('H4',4,3.1,303.78177643,323.78177643,10),('H5',5,4.1,293.78177643,313.78177643,20)]:
 geom=shape(r,mode+'_Sleeve_Source',ring(af,inner,z0,z1),None,(.2,.8,.45,1) if mode=='H4' else (.25,.55,.9,1))
 mech=r.BuildMechanism(MAKE_ROBOT_1T,[None,geom],[],[0],[0],[1],[0],[stroke],eye(4),eye(4),mode+'_Telescopic_Sleeve_CONCEPT');assert mech.Valid();mech.Parent().setParent(axis);mech.Parent().setPose(eye(4));mech.Parent().setVisible(False);geom.Delete();mech.setJoints([0])
 print('BUILT',mode,flush=True)
# A hollow bearing/selector housing, axial detent indicators and keyed drive ring.
shape(r,'Adaptive_Bit_Selector_Housing_CONCEPT',ring(16,11,278.78177643,293.78177643,48),axis,(.35,.4,.48,1))
shape(r,'Adaptive_Bit_Keyed_Drive_CONCEPT',ring(10,6.5,293.78177643,298.78177643,12),axis,(.65,.65,.67,1))
lock=r.AddFrame('Bit_Mode_State',axis);lock.setVisible(False)
for i,x in enumerate([-1,1]):box(r,'Axial_Detent_'+str(i+1)+'_CONCEPT',[3,3,5],transl(x*9,0,286.28177643),axis,(.85,.2,.15,1))
modes=[{'mode':'MODE_H3','hex_mm':3,'screw':'M4','pitch_mm':.7,'h4_extension_mm':0,'h5_extension_mm':0,'tcp_z_mm':333.78177643},{'mode':'MODE_H4','hex_mm':4,'screw':'M5','pitch_mm':.8,'h4_extension_mm':10,'h5_extension_mm':0,'tcp_z_mm':333.78177643},{'mode':'MODE_H5','hex_mm':5,'screw':'M6','pitch_mm':1.,'h4_extension_mm':10,'h5_extension_mm':20,'tcp_z_mm':333.78177643}]
for m in modes:m.update(status='Concept kinematic selection only',axial_lock='Simulated joint-position latch, no real sensor',torque_validation=False,thin_sleeve_wall_nominal_mm=.45)
dump('Adaptive_Tool_Modes.json',modes)
r.setParam('Bit_Mode_State','MODE_H3');r.setParam('BIT_MODE_READY','1');r.setParam('AXIAL_LOCK_SIMULATED','1');r.setParam('SPINDLE_RPM','0')
update(r);r.Save(str(ROOT/'Group14_3Robot_Repaired.rdk'),s);print('TOOLS_REPAIRED',tool.PoseTool().Pos(),flush=True)
