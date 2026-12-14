from repair_common import *
trial=read('RA2_Gripper_Mate_Trial.json');manifest=read('RA2_Gripper_Mesh_Manifest.json')
native=np.vstack([np.load(ROOT/'cad'/m['file']) for m in manifest if np.linalg.norm(trial['deltas_mm'][m['name']])<.01])
mount=np.array((rotz(pi/4)*transl(75,0,27.75)).rows);delta=rotz(pi/4)*transl(75,0,-52.25)
expected=native@mount[:3,:3].T+mount[:3,3]
current=np.load(ROOT/'data/Current_Gripper_Static_Mesh.npy')[:,:3]
assert expected.shape==current.shape,(expected.shape,current.shape)
inverse=np.array(invH(delta).rows);corrected=current@inverse[:3,:3].T+inverse[:3,3]
error_before=float(np.max(np.abs(current-expected)));error_after=float(np.max(np.abs(corrected-expected)))
print('ALIGNMENT',error_before,error_after,flush=True)
assert error_after<.005,'Unexpected mesh relationship; do not guess a transform'
r=connect();r.Render(False);tool=item(r,'RA2_ActualCAD_Gripping_TCP_CANDIDATE');tool.setGeometryPose(invH(delta),True)
fr=item(r,'RA2_FR5');world=np.array((fr.PoseAbs()*fr.SolveFK(fr.Joints())).rows);world_mesh=expected@world[:3,:3].T+world[:3,3]
b=tool.setParam('BoundingBox');bbox_error=float(np.max(np.abs(np.r_[b['min'],b['max']]-np.r_[world_mesh.min(0),world_mesh.max(0)])))
assert bbox_error<.01,bbox_error
dump('Flange_Static_Mesh_Normalisation.json',{'vertices_compared':len(current),'error_before_mm':error_before,'error_after_rigid_correction_mm':error_after,'world_bbox_error_mm':bbox_error,'method':'All original static CAD vertices transformed to measured mounting plane; repeated delta removed after saved partial update was detected','tool_tcp':tool.PoseTool().rows})
r.Save(str(ROOT/'Group14_3Robot_Repaired.rdk'),station(r));print('NORMALISED_SAVED',bbox_error,flush=True);r.Disconnect()
