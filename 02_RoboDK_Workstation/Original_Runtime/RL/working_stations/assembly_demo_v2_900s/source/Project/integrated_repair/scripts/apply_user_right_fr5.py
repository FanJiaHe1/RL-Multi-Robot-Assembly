from repair_common import *
r=connect();s=r.ActiveStation()
r.Save(str(ROOT/'data/Checkpoint_Before_Right_FR5.rdk'),s)
capture(r,'03_Before_Side_Swap_Top.png',transl(0,0,-5200)*transl(-2400,0,-750))
before={n:item(r,n).PoseAbs().rows for n in ['RA1_PiPER','RA2_FR5','RA3_PiPER','Conveyor_A_Infeed_Layout','Conveyor_B_Infeed_Layout']}
# Explicit latest user correction: physical right side contains FR5 and parts1/3/5/7.
item(r,'RA2_FR5_Base').setPose(transl(2350,250,700)*rotz(pi/2))
item(r,'RA1_PiPER_Base').setPose(transl(1600,250,1050))
item(r,'RA2_FR5_Pedestal_CONCEPT').setPose(transl(2350,250,350))
item(r,'RA1_PiPER_Pedestal_CONCEPT').setPose(transl(1600,250,525))
item(r,'Conveyor_A_Infeed_Layout').setPose(transl(3500,800,0)*rotz(pi))
item(r,'Conveyor_B_Infeed_Layout').setPose(transl(700,500,0))
update(r)
alloc=read('Infeed_Allocation.json')
for row in alloc:
 p=item(r,row['name']);row['initial_world_pose']=p.PoseAbs().rows;row['bbox']=p.setParam('BoundingBox');layout=item(r,row['conveyor']+'_Layout');row['pick_center_world']=(layout.PoseAbs()*transl(850,150,750)).Pos();row['side']='RIGHT' if row['owner']=='RA2_FR5' else 'LEFT';row['latest_user_instruction']='2026-11-13 FR5 right including its component1/3/5/7 conveyor; RA1 left'
dump('Infeed_Allocation.json',alloc)
dump('Robot_Position_Repair.json',[{'name':n,'before':b,'after':item(r,n).PoseAbs().rows,'decision':'Latest user instruction FR5 right, PiPER left; RA3 unchanged; tools and contents follow parent frames'} for n,b in before.items()])
# Fixed final CAD transforms are deliberately not transformed by the base swap.
dump('Base_Swap_Frame_Audit.json',{'new_bases':{n:item(r,n).PoseAbs().rows for n in ['RA1_PiPER','RA2_FR5','RA3_PiPER']},'fixture_world':item(r,'Central_Fixture_Product_Datum').PoseAbs().rows,'target_policy':'Recompute IK from fixed world task poses; old joint targets disabled, never replayed','model':'Existing FR5 retained, no kinematics/limits modified','output_owner':'RA2_FR5, conditional on complete product and load validation'})
capture(r,'04_After_Side_Swap_Top.png',transl(0,0,-5200)*transl(-2400,0,-750))
r.Save(str(ROOT/'Group14_3Robot_Repaired.rdk'),s);print('SIDE_SWAP_SAVED',flush=True)
