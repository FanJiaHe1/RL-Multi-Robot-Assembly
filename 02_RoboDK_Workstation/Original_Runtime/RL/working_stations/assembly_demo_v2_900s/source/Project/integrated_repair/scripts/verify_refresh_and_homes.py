from repair_common import *
from collision_validator import apply_map,physical_items,bounds
r=connect();r.Render(False);r.TIMEOUT=180;r.COM.settimeout(180);timings=[]
def timed(label,fn):
 start=time.perf_counter();value=fn();elapsed=time.perf_counter()-start;timings.append({'label':label,'seconds':elapsed});print(label,round(elapsed,3),flush=True);return value
o=item(r,'Conveyor_A_Infeed_Spare_CarrierPlate_ON_FLOOR');p=o.PoseAbs();checks=[]
for z in [15,25,15]:
 T=Mat([row[:] for row in p.rows]);T.setPos([p[0,3],p[1,3],z]);o.setPoseAbs(T);timed('Update_only_Z'+str(z),r.Update);bb=o.setParam('BoundingBox');checks.append({'center_z':z,'min_z':bb['min'][2]});assert abs(bb['min'][2]-(z-15))<.001,bb
report=read('Safe_Home_Probe.json');homes=report['candidates'][0]['joints'];assert not report['candidates'][0]['collisions']
for n,q in homes.items():item(r,n).setJoints(q)
timed('Update_homes',r.Update);timed('Restore_map_and_global_ON',lambda:apply_map(r));n=timed('Collisions',r.Collisions)
pairs=[] if n==0 else [[a.Name(),b.Name(),i,j] for a,b,i,j in r.CollisionPairs()]
bad=bounds(r,physical_items(r));assert not pairs and not bad,(pairs,bad)
for name,q in homes.items():item(r,name).setJointsHome(q)
report['selected']=homes;report['final_recheck']={'collisions':pairs,'boundary_fail':bad,'spare_plates_corrected':True,'ground_slab_z_below_floor_excluded_only':True}
dump('Safe_Home_Probe.json',report);dump('API_Refresh_Profiling.json',{'timings':timings,'single_update_bbox_checks':checks,'status':'PASS'})
r.Save(str(ROOT/'Group14_3Robot_Repaired.rdk'),station(r));print('HOMES_VERIFIED_SAVED',flush=True);r.Disconnect()
