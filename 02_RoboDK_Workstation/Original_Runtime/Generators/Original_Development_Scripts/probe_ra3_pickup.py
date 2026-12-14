from pathlib import Path
import sys,json,math
ROOT=Path.cwd();sys.path.insert(0,str(ROOT));sys.dont_write_bytecode=True
from src.backends.robodk_backend import RoboDKExecutionBackend,atomic_json,compare_snapshots
from src.assembly.first_feed import run_first_feed,copied_helpers

b=RoboDKExecutionBackend(ROOT)
out={'scope':'M1 first screw pickup feasibility; no fastening completion'}
with b.ownership():
 try:
  b.connect();initial=b.reset()['snapshot']
  out['feed']=run_first_feed(b,18)
  with copied_helpers(b) as (c,v,s):
   import screw_tool_controller as toolmod
   r=b.link;rb=c.item(r,'RA3_PiPER');tool=c.item(r,'Screwdriver_TCP');screw=c.item(r,'R2_Fastening_socket head cap screw_iso-4')
   original_update=toolmod.update
   def checked_update(r):
    original_update(r)
    pairs=[[a.Name(),z.Name(),i,j] for a,z,i,j in r.CollisionPairs()] if r.Collisions() else []
    if pairs:raise RuntimeError(('Tool mode collision',pairs))
   toolmod.update=checked_update
   try:
    with s.ScopedCollisionMap(r,['H4_Telescopic_Sleeve_CONCEPT','H5_Telescopic_Sleeve_CONCEPT'],'RA3_Mode_Probe'):
     out['tool_select']=toolmod.ScrewToolController(r).select('MODE_H4',True,False)
   finally:toolmod.update=original_update
   rb.setPoseTool(tool);rb.setPoseFrame(rb.Parent())
   print('HEAD',screw.PoseAbs().rows,'TCP',tool.PoseTool().rows,flush=True)
   out['head_pose']=screw.PoseAbs().rows;out['screw_bbox']=screw.setParam('BoundingBox');out['tcp']=tool.PoseTool().rows
   C=c.Mat([[0,0,1,0],[1,0,0,0],[0,1,0,0],[0,0,0,1]])
   home=rb.Joints().list();out['candidates']=[]
   with s.ScopedCollisionMap(r,['RA3_PiPER'],'RA3_Pickup_Path_Probe'):
    for k in range(6):
     pick=screw.PoseAbs()*c.transl(1.8,0,0)*C*c.rotz(k*math.pi/3)
     approach=pick*c.transl(0,0,-60)
     solutions=rb.SolveIK_All(c.invH(rb.PoseAbs())*approach,rb.PoseTool(),c.eye(4))
     qs=solutions.tr().rows if solutions.size(1) else []
     lo,hi,_=rb.JointLimits()
     qs=[q[:6] for q in qs if all(l-1e-6<=x<=h+1e-6 for x,l,h in zip(q[:6],lo.list(),hi.list()))]
     qs.sort(key=lambda q:sum((a-z)**2 for a,z in zip(q,home)))
     for q in qs[:2]:
      rcj=v.official_joint_test(rb,home,q)
      rcl=v.official_linear_test(rb,q,c.invH(rb.PoseAbs())*pick) if rcj==0 else None
      row={'roll_deg':k*60,'approach_joints':q,'pick_world':pick.rows,'approach_world':approach.rows,'MoveJ_Test':rcj,'MoveL_Test':rcl}
      out['candidates'].append(row);print('CANDIDATE',k*60,rcj,rcl,flush=True)
      if rcj==0 and rcl==0:out['chosen']=row;break
     if out.get('chosen'):break
   out['status']='PICKUP_PATH_CANDIDATE_PASS' if out.get('chosen') else 'BLOCKED_NO_PICKUP_PATH'
 except Exception as e:
  out.update(status='BLOCKED',error=repr(e));print('ERROR',repr(e),flush=True)
 finally:
  try:out['reset_differences']=compare_snapshots(initial,b.reset()['snapshot'])
  except Exception as e:out['reset_error']=repr(e)
  atomic_json(ROOT/'reports/RA3_Pickup_Feasibility.json',out);b.disconnect()
print(json.dumps({k:v for k,v in out.items() if k not in ['candidates','head_pose','screw_bbox','tcp','chosen']},ensure_ascii=False))
