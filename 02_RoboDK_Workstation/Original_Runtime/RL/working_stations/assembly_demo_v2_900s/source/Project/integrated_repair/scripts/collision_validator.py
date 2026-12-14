"""Offline collision map and fine-sampled motion validation. Never disables global checking."""
from repair_common import *
import itertools
DISPLAY_PREFIX=('Boundary_Display','Envelope_VisualRotationMarker_','SafetyZone_')
def physical_items(r):
 return [o for o in r.ItemList() if o.Type() in [2,4,5] and not o.Name().startswith(DISPLAY_PREFIX) and o.Name()!='Legacy6_Worm_Combined_REFERENCE_ONLY']
def build_map(r):
 old=read('Collision_Map.json')['rows'];prior={tuple((a,b,i,j)):(on,why) for a,b,i,j,on,why in old}
 physical=physical_items(r);links=[]
 for o in physical:
  n=6 if o.Type()==2 and len(o.Joints().list())==6 else 6 if o.Name()=='RA1_RobotiQ_2F85_Mechanism' else 1 if o.Type()==2 else 0
  links.extend((o,o.Name(),k) for k in range(n+1))
 rows=[]
 infeed={a['name']:a['conveyor'] for a in read('Infeed_Allocation.json')}
 for (a,an,i),(b,bn,j) in itertools.combinations(links,2):
  pair={an,bn};on,why=prior.get((an,bn,i,j),prior.get((bn,an,j,i),(1,'All physical geometry checked')))
  # Removed source supports must not remain active exceptions after relocation.
  if 'Static supply buffer' in why:on,why=1,'Old buffer support no longer applies'
  if an==bn and abs(i-j)<=1:on,why=0,'Manufacturer adjacent link interface'
  for pn,cn in infeed.items():
   if pair=={pn,cn} and (i if an==cn else j)==0:
    on,why=0,'Direct belt support only while bound to its infeed frame; transport bounds checked separately'
  if pair=={'Central_Worktable_OFFICIAL_LIBRARY_400x360x750','Fixture_Carrier_CONCEPT'}:on,why=0,'Fixture bottom Z750 seated on table top Z750'
  if 'Floor_Concept' in pair and any(n=='Central_Worktable_OFFICIAL_LIBRARY_400x360x750' or n.endswith('_Spare_CarrierPlate_ON_FLOOR') for n in pair):on,why=0,'Physical support on floor Z0'
  if pair=={'RA2_FR5','RA2_FR5_Adapter_Concept'} and (i if an=='RA2_FR5' else j)==6:on,why=0,'Adapter underside coincident with robot flange mounting plane'
  if pair=={'RA2_ActualCAD_Gripping_TCP_CANDIDATE','RA2_FR5_Adapter_Concept'}:on,why=0,'Identified extension mounting plane at adapter top Z12; does not exempt other robot links'
  if pair=={'Adaptive_Bit_Selector_Housing_CONCEPT','RA3_Kolver_KDS_MT1_5_OfficialCAD_CONCEPT_Mount'}:on,why=0,'Concept selector to driver chuck mount; detailed bearing fit unverified'
  if pair=={'H3_Central_Shaft_CONCEPT','RA3_Kolver_KDS_MT1_5_OfficialCAD_CONCEPT_Mount'}:on,why=0,'Same identified bit/chuck insertion interface as the prior H3 bit; torque and bearing fit unverified'
  if pair=={'Adaptive_Bit_Keyed_Drive_CONCEPT','RA3_Kolver_KDS_MT1_5_OfficialCAD_CONCEPT_Mount'}:on,why=0,'Drive-ring underside Z293.781776 seats on chuck end at Z293.781769; coplanar mounting contact, detailed key fit unverified'
  rows.append([an,bn,i,j,on,why])
 data={'rows':rows,'enabled':sum(x[4] for x in rows),'global_collision_on':True,'joint_step_deg':2,'linear_step_mm':5,'display_excluded':list(DISPLAY_PREFIX)}
 dump('Integrated_Collision_Map.json',data);apply_map(r);return data
def apply_map(r):
 rows=read('Integrated_Collision_Map.json')['rows'];it={o.Name():o for o in r.ItemList()};valid=[x.copy() for x in rows if x[0] in it and x[1] in it]
 allocation={a['name']:a for a in read('Infeed_Allocation.json')}
 for row in valid:
  if row[5].startswith('Direct belt support'):
   pn=next((n for n in row[:2] if n in allocation),None)
   if pn and it[pn].Parent().Name()!=allocation[pn]['frame']:row[4]=1
 r.setCollisionActivePairList([x[4] for x in valid],[it[x[0]] for x in valid],[it[x[1]] for x in valid],[x[2] for x in valid],[x[3] for x in valid])
 r.TIMEOUT=180;r.COM.settimeout(180);r.setCollisionActive(COLLISION_ON)
 return len(valid)
def set_support(r,part,conveyor,enabled):
 r.setCollisionActivePair(int(enabled),part,conveyor,0,0)
def bounds(r,objects):
 bad=[]
 for o in objects:
  b=o.setParam('BoundingBox')
  if not max(b['size']):continue
  lo=np.array(b['min']);hi=np.array(b['max'])
  # The ground slab is the floor datum, not equipment above that datum.
  # Its XY extents and top surface still must meet the workcell envelope.
  if o.Name()=='Floor_Concept' and abs(hi[2])<.001:lo[2]=0
  if np.any(lo<[0,-1215,-.02]) or np.any(hi>[12200,1215,2590]):bad.append([o.Name(),b])
 return bad
def official_joint_test(robot,q0,q1):
 lo,hi,_=robot.JointLimits();q0=np.asarray(q0);q1=np.asarray(q1)
 if np.any(q0<lo.list()) or np.any(q0>hi.list()) or np.any(q1<lo.list()) or np.any(q1>hi.list()):raise ValueError('Manufacturer joint limit exceeded')
 old=robot.Joints().list()
 try:return robot.MoveJ_Test(q0.tolist(),q1.tolist(),2)
 finally:robot.setJoints(old)
def official_linear_test(robot,q0,pose):
 old=robot.Joints().list()
 try:return robot.MoveL_Test(q0,pose,5)
 finally:robot.setJoints(old)
if __name__=='__main__':
 r=connect();print('BUILD_MAP',flush=True);d=build_map(r);print('MAP_APPLIED',len(d['rows']),flush=True);c=contacts(r);dump('Static_Collision_After_Repair.json',{'pairs':c,'enabled':d['enabled'],'pair_count':len(d['rows'])});print('COLLISION_MAP',d['enabled'],'CONTACTS',c,flush=True);r.Disconnect()
