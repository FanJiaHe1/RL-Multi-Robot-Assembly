from repair_common import *
r=Robolink(port=20500);assert r.RunMode()==RUNMODE_SIMULATE
s=r.ActiveStation();assert s.Name() in ['the new',STATION];s.setName(STATION)
r.Command('ApiUpdateAlways','1')
capture(r,'01_Before_Top.png',transl(0,0,-6500)*transl(-2700,0,-750))
capture(r,'01_Before_Overview.png',transl(0,0,-6000)*rotx(-.6)*transl(-2700,0,-750))
# P1: exact world coordinates already satisfy left=lower world X, right=higher X.
rows=[]
for name in ['RA1_PiPER','RA2_FR5','RA3_PiPER']:
 o=item(r,name);rows.append({'name':name,'base_frame':o.Parent().Name(),'before':o.PoseAbs().rows,'after':o.PoseAbs().rows,'decision':'Retained: RA2 X1600 < fixture X2000 < RA1 X2350; RA3 unchanged','model':'FAIRINO FR5' if name=='RA2_FR5' else 'AgileX PiPER'})
dump('Robot_Position_Repair.json',rows)
table=r.AddFile(str(pathlib.Path(r.getParam('PATH_LIBRARY'))/'Object Table.wrl'));assert table.Valid();table.setName('Central_Worktable_OFFICIAL_LIBRARY_400x360x750')
update(r);b=table.setParam('BoundingBox');sz=np.array(b['size']);assert min(sz)>0;table.Scale((np.array([400,360,750])/sz).tolist());update(r)
b=table.setParam('BoundingBox');c=(np.array(b['min'])+b['max'])/2;delta=np.array([2000,0,0])-np.r_[c[:2],b['min'][2]];table.setPose(transl(*delta));update(r)
dump('Worktable_Design.json',{'source':str(pathlib.Path(r.getParam('PATH_LIBRARY'))/'Object Table.wrl'),'original_bbox':b,'bbox':table.setParam('BoundingBox'),'dimensions_mm':[400,360,750],'workstation_top_mm':780,'conveyor_top_mm':750,'method':'Official library table resized only as concept environment; fixed central fixture bottom at750, not a conveyor part','product_scale_changed':False})
allocations=[]
spec=[('A','RA2_FR5',[(1,'Base Plat',720),(3,'Lead Screw',510),(5,'Adapter Platform',335),(7,'Worm Gear',115)]),('B','RA1_PiPER',[(2,'Support Base',750),(4,'Lead Screw Motor',600),(6,'Legacy6_M5_Worm_Shaft_FK10',450),(6,'Legacy6_M6_Worm_Motor_Mount_Coupling',300),(8,'Robotic Arm Mounting Plate',150)])]
for code,owner,parts in spec:
 name='Conveyor_'+code+'_Infeed';conv=item(r,name);conv.setJoints([0]);layout=item(r,name+'_Layout')
 # Existing plate is a genuine spare carrier, placed on the floor in the stock area.
 spare=item(r,name+'_CarrierPlate_CONCEPT');spare.setParentStatic(s);P=spare.PoseAbs();P.setPos([3850,450 if code=='A' else 800,0]);spare.setPoseAbs(P);spare.setName(name+'_Spare_CarrierPlate_ON_FLOOR');spare.setVisible(True)
 for number,pn,x in parts:
  p=item(r,pn);update(r);bb=p.setParam('BoundingBox');cen=(np.array(bb['min'])+bb['max'])/2
  frame=r.AddFrame('Infeed_'+code+'_C'+str(number)+('_M5' if 'M5_Worm' in pn else '_M6' if 'M6_Worm' in pn else ''),conv);frame.setPose(transl(x,150,0));frame.setVisible(False)
  desired=(layout.PoseAbs()*transl(x,150,750)).Pos();T=p.PoseAbs();T.setPos((np.array(T.Pos())+np.array(desired)-np.r_[cen[:2],bb['min'][2]]).tolist());p.setParentStatic(frame);p.setPoseAbs(T);update(r)
  b=p.setParam('BoundingBox');allocations.append({'component':number,'name':pn,'owner':owner,'conveyor':name,'frame':frame.Name(),'frame_pose':frame.Pose().rows,'part_pose':p.Pose().rows,'initial_world_pose':p.PoseAbs().rows,'bbox':b,'initial_axis_x_mm':x,'pick_axis_mm':850-x,'pick_center_world':(layout.PoseAbs()*transl(850,150,750)).Pos(),'transverse_width_mm':b['size'][1],'belt_width_mm':300,'support_bottom_z_mm':b['min'][2],'support_top_z_mm':750,'mode':'Direct belt transport; per-part carrier frame without a physical pallet','supply_validated':False})
dump('Infeed_Allocation.json',allocations)
# Historical programs remain inspectable but cannot silently execute paths using old root locations.
archive=r.AddFrame('Historical_Programs_NOT_FOR_EXECUTION',s);archive.setVisible(False)
for p in list(r.ItemList()):
 if p.Type() in [ITEM_TYPE_PROGRAM,ITEM_TYPE_PROGRAM_PYTHON]:
  p.setName('LEGACY_DISABLED__'+p.Name());p.setParent(archive)
dump('Layout_Repair_Checkpoint.json',{'station':STATION,'p1':'Base positions already correct; fixed view makes left/right unambiguous','P5':'User clarified Component2 Support Base, no separate detection device','components':len(allocations),'table':table.setParam('BoundingBox')})
capture(r,'02_After_Layout_Top.png',transl(0,0,-5200)*transl(-2400,0,-750))
r.Save(str(ROOT/'Group14_3Robot_Repaired.rdk'),s)
print('LAYOUT_REPAIR_SAVED',len(allocations),flush=True)
