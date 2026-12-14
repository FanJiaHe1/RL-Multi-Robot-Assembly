from repair_common import *
from collision_validator import apply_map,contacts,bounds,physical_items
r=connect();r.Render(False);r.TIMEOUT=180;r.COM.settimeout(180)
apply_map(r);pairs=contacts(r);bad=bounds(r,physical_items(r));assert not pairs,pairs;assert not bad,bad
fr5=item(r,'RA2_FR5');assert np.max(abs(np.array(fr5.PoseAbs().rows)-np.array((transl(2350,250,700)*rotz(pi/2)).rows)))<.001
assert np.max(abs(np.array(item(r,'RA1_Gripper_Flange_Mount_CONCEPT').Pose().rows)-np.eye(4)))<1e-8
restored=[]
for p in read('Infeed_Allocation.json'):
 o=item(r,p['name']);err=float(np.max(abs(np.array(o.PoseAbs().rows)-np.array(p['initial_world_pose']))))
 assert o.Parent().Name()==p['frame'] and err<.001,(p['name'],'Infeed reset differs',err)
 restored.append({'name':p['name'],'parent':o.Parent().Name(),'world_matrix_error':err})
for p in read('External_Screw_Inventory.json'):
 o=item(r,p['rdk_name']);err=float(np.max(abs(np.array(o.PoseAbs().rows)-np.array(p['inventory_world_pose']))))
 assert o.Parent().Name()=='Connecting_Screw_Inventory_CONCEPT' and err<.001,(p['rdk_name'],'Screw reset differs',err)
 restored.append({'name':p['rdk_name'],'parent':o.Parent().Name(),'world_matrix_error':err})
dump('Final_Reset_Pose_Verification.json',{'objects_checked':len(restored),'rows':restored})
tcp=item(r,'RA2_ActualCAD_Gripping_TCP_CANDIDATE').PoseTool()
orientation_review={}
for filename in ['Finished_Product_External_Transfer.json','Finished_Product_Upright_Transfer.json','Finished_Product_With_Screws_Transfer.json']:
 if not (ROOT/'data'/filename).exists():continue
 d=read(filename);rows=[]
 for m in d.get('motions',[]):
  if m['label']!='Finished_Carry_To_Output':continue
  if m['kind']=='MoveJ':
   q0=np.array(m['q0']);q1=np.array(m['q1']);R0=np.array((fr5.PoseAbs()*fr5.SolveFK(q0.tolist())*tcp).rows)[:3,:3]
   angles=[]
   for q in np.linspace(q0,q1,int(np.ceil(max(abs(q1-q0))/2))+1):
    R=np.array((fr5.PoseAbs()*fr5.SolveFK(q.tolist())*tcp).rows)[:3,:3]
    angles.append(float(np.degrees(np.arccos(np.clip((np.trace(R@R0.T)-1)/2,-1,1)))))
   rows.append({'type':'MoveJ','max_abs_joint_change_deg':max(abs(q1-q0)),'TCP_orientation_sample_max_deg':max(angles),'FK_joint_step_deg':2})
  else:
   lift=next(x for x in d['motions'] if x['label']=='Finished_Lift')
   R0=np.array(lift['target_world'])[:3,:3];R1=np.array(m['target_world'])[:3,:3]
   angle=float(np.degrees(np.arccos(np.clip((np.trace(R1@R0.T)-1)/2,-1,1))))
   assert angle<.001,('Carry orientation is not constant',angle)
   rows.append({'type':'MoveL','orientation':'Same downward start/end TCP orientation; native linear interpolation','start_end_orientation_error_deg':angle,'collision_result':m['result']})
 orientation_review[filename]={'status':d['status'],'carry':rows}
dump('Motion_Path_Orientation_Review.json',orientation_review)
r.Save(str(ROOT/'Group14_3Robot_Repaired.rdk'),station(r))
# The installed RoboDK may restore defaults during Save. Restore and recheck
# the approved map after the final save without issuing a second Save.
apply_map(r);pairs=contacts(r);assert not pairs,pairs
dump('Latest_Saved_Reset_Verification.json',{'station':station(r).Name(),'runmode':r.RunMode(),'FR5_world_base':fr5.PoseAbs().rows,'global_collision_on':True,'collisions_after_save_and_map_restore':pairs,'boundary_fail':bad,'RA1_mount_to_flange':item(r,'RA1_Gripper_Flange_Mount_CONCEPT').Pose().rows,'main_state':'Nine main components restored to infeed frames; 26 screws restored to inventory; robots at waiting poses','restored_objects_checked':len(restored),'restore_map_after_reopen_required':True})
r.Render(True);r.Disconnect();print('FINAL_MAIN_SAVED_AND_CHECKED',flush=True)
