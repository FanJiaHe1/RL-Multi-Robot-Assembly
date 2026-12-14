from repair_common import *
r=connect();r.Render(False);s=station(r);step=int(sys.argv[1]);params=dict(r.getParams());status=int(float(params.get('RA3_TOOL_REPAIR_STEP',0)))
print('BEGIN_RA3',step,'CURRENT',status,flush=True)
assert status==step-1,'Resume from the next saved step; never duplicate geometry'
def ring(af,inner,z0,z1,n=6):
 a=np.arange(n)*2*pi/n+pi/6;rad=af/(2*math.cos(pi/n));out=np.column_stack([rad*np.cos(a),rad*np.sin(a)]);ins=np.zeros((n,2)) if not inner else out*(inner/af);tri=[]
 for j in range(n):
  k=(j+1)%n;O=np.r_[out[j],z0];P=np.r_[out[k],z0];Q=np.r_[out[k],z1];V=np.r_[out[j],z1];A=np.r_[ins[j],z0];B=np.r_[ins[k],z0];C=np.r_[ins[k],z1];D=np.r_[ins[j],z1]
  tri.extend([O,P,Q,O,Q,V,A,D,C,A,C,B,O,A,B,O,B,P,V,Q,C,V,C,D])
 return np.array(tri)
if step==1:
 item(r,'RA3_Hex3_Bit_CONCEPT').Delete()
 axis=item(r,'RA3_Independent_Spindle_Animation');axis.setName('Screwdriver_Axis');axis.setPose(eye(4));axis.setVisible(False)
 tcp=item(r,'RA3_Driver_TCP_CANDIDATE');tcp.setName('Screwdriver_TCP');tcp.setPoseTool(transl(0,0,333.78177643))
 shape(r,'H3_Central_Shaft_CONCEPT',ring(3,0,283.78177643,333.78177643),axis,(.9,.7,.16,1))
elif step==2:
 axis=item(r,'Screwdriver_Axis')
 for mode,af,inner,z0,z1,stroke in [('H4',4,3.1,303.78177643,323.78177643,10),('H5',5,4.1,293.78177643,313.78177643,20)]:
  name=mode+'_Telescopic_Sleeve_CONCEPT';mech=r.Item(name,ITEM_TYPE_ROBOT)
  if not mech.Valid():
   geom=r.Item(mode+'_Sleeve_Source',ITEM_TYPE_OBJECT)
   if not geom.Valid():geom=shape(r,mode+'_Sleeve_Source',ring(af,inner,z0,z1),None,(.2,.8,.45,1) if mode=='H4' else (.25,.55,.9,1))
   try:mech=r.BuildMechanism(MAKE_ROBOT_1T,[None,geom],[],[0],[0],[1],[0],[stroke],eye(4),eye(4),name)
   except TimeoutError:
    # A timed-out create can still have succeeded. Reconnect and inspect it;
    # never repeat the mutation merely because its response was lost.
    print('CREATE_RESPONSE_TIMEOUT_LOOKUP',mode,flush=True);r.Disconnect();r=connect();r.Render(False);s=station(r);axis=item(r,'Screwdriver_Axis');mech=item(r,name)
  assert mech.Valid() and mech.Name()==name
  low,high,_=mech.JointLimits();assert len(low.list())==1 and abs(low.list()[0])<.001 and abs(high.list()[0]-stroke)<.001
  parent=mech.Parent();assert parent.Type()==ITEM_TYPE_FRAME,('Unexpected mechanism parent',parent.Type())
  parent.setParent(axis);parent.setPose(eye(4));parent.setVisible(False)
  geom=r.Item(mode+'_Sleeve_Source',ITEM_TYPE_OBJECT)
  if geom.Valid():geom.Delete()
  mech.setJoints([0]);r.Save(str(ROOT/'data'/('RA3_'+mode+'_Checkpoint.rdk')),s);print('BUILT',mode,flush=True)
elif step==3:
 axis=item(r,'Screwdriver_Axis')
 shape(r,'Adaptive_Bit_Selector_Housing_CONCEPT',ring(16,11,278.78177643,293.78177643,48),axis,(.35,.4,.48,1))
 shape(r,'Adaptive_Bit_Keyed_Drive_CONCEPT',ring(10,6.5,293.78177643,298.78177643,12),axis,(.65,.65,.67,1))
 lock=r.AddFrame('Bit_Mode_State',axis);lock.setVisible(False)
 for i,x in enumerate([-1,1]):box(r,'Axial_Detent_'+str(i+1)+'_CONCEPT',[3,3,5],transl(x*9,0,286.28177643),axis,(.85,.2,.15,1))
 modes=[{'mode':'MODE_H3','hex_mm':3,'screw':'M4','pitch_mm':.7,'h4_extension_mm':0,'h5_extension_mm':0,'tcp_z_mm':333.78177643},{'mode':'MODE_H4','hex_mm':4,'screw':'M5','pitch_mm':.8,'h4_extension_mm':10,'h5_extension_mm':0,'tcp_z_mm':333.78177643},{'mode':'MODE_H5','hex_mm':5,'screw':'M6','pitch_mm':1.,'h4_extension_mm':10,'h5_extension_mm':20,'tcp_z_mm':333.78177643}]
 for m in modes:m.update(status='Concept kinematic selection; not torque-certified',axial_lock='Simulated position latch',torque_validation=False,thin_sleeve_wall_nominal_mm=.45)
 dump('Adaptive_Tool_Modes.json',modes)
 for key,val in [('Bit_Mode_State','MODE_H3'),('BIT_MODE_READY','1'),('AXIAL_LOCK_SIMULATED','1'),('SPINDLE_RPM','0')]:r.setParam(key,val)
else:raise ValueError(step)
r.setParam('RA3_TOOL_REPAIR_STEP',str(step));r.Save(str(ROOT/'Group14_3Robot_Repaired.rdk'),s)
print('SAVED_RA3_STEP',step,flush=True);r.Disconnect()
