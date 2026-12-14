from repair_common import *
from collision_validator import apply_map,physical_items,bounds
r=connect();r.Render(False);apply_map(r)
arms={n:item(r,n) for n in ['RA1_PiPER','RA2_FR5','RA3_PiPER']};initial={n:o.Joints().list() for n,o in arms.items()}
candidates=[{'RA1_PiPER':[90,70,-70,0,0,0],'RA2_FR5':[0,-90,-90,0,90,0],'RA3_PiPER':[140,70,-70,0,0,0]},
 {'RA1_PiPER':[90,70,-70,0,0,0],'RA2_FR5':[0,-90,90,-90,-90,0],'RA3_PiPER':[140,70,-70,0,0,0]},
 {'RA1_PiPER':[120,70,-70,0,0,0],'RA2_FR5':[0,-90,90,-90,-90,0],'RA3_PiPER':[-140,70,-70,0,0,0]}]
result={'scope':'Static reset-pose selection; no path from the previous state is claimed','initial':initial,'candidates':[],'selected':None}
for qset in candidates:
 for name,q in qset.items():
  lo,hi,_=arms[name].JointLimits();assert np.all(np.array(q)>=np.array(lo.list())-.001) and np.all(np.array(q)<=np.array(hi.list())+.001)
  arms[name].setJoints(q)
 pairs=contacts(r);bb=bounds(r,physical_items(r));row={'joints':qset,'collisions':pairs,'boundary_fail':bb}
 result['candidates'].append(row);dump('Safe_Home_Probe.json',result);print('HOME_CANDIDATE',len(result['candidates']),len(pairs),len(bb),flush=True)
 if not pairs and not bb:result['selected']=qset;break
if result['selected']:
 for name,q in result['selected'].items():arms[name].setJointsHome(q)
 r.Save(str(ROOT/'Group14_3Robot_Repaired.rdk'),station(r))
else:
 for name,q in initial.items():arms[name].setJoints(q)
dump('Safe_Home_Probe.json',result);print('SELECTED',result['selected'],flush=True);r.Disconnect()
