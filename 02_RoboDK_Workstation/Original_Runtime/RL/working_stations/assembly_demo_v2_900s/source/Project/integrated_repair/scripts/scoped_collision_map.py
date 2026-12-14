"""Exact rigid-motion partition of a fully checked scene, for one API operation.

Pairs with identical rigid transforms cannot acquire a new collision during that
operation. All pairs with relative motion remain enabled, including held parts.
Never use this scope for concurrent controllers, parent changes or new geometry.
The complete map is restored on exit; global collision checking stays enabled.
"""
from repair_common import *
from collision_validator import apply_map

def needs_dynamic_check(a,b):
 return a!=b and (a!='FIXED' or b!='FIXED')

class ScopedCollisionMap:
 def __init__(self,r,axes,label,exceptions=(),movable_objects=(),baseline_contacts=()):
  self.r=r;self.axes=set(axes);self.label=label;self.free_objects=set(movable_objects);self.exceptions={frozenset(((a,i),(b,j))) for a,b,i,j in exceptions}
  self.baseline={frozenset(((a,i),(b,j))) for a,b,i,j in baseline_contacts}
 def __enter__(self):
  r=self.r
  objects=r.ItemList();self.items={o.Name():o for o in objects};self.parents={o.Name():o.Parent().Name() for o in objects if o.Type()!=ITEM_TYPE_STATION}
  self.axis_dofs={n:(6 if n=='RA1_RobotiQ_2F85_Mechanism' else len(item(r,n).Joints().list())) for n in self.axes}
  self.static_joints={n:o.Joints().list() for n,o in self.items.items() if o.Type()==ITEM_TYPE_ROBOT and n not in self.axes}
  self.original_poses={n:o.Pose().rows for n,o in self.items.items() if o.Type() in [ITEM_TYPE_FRAME,ITEM_TYPE_OBJECT,ITEM_TYPE_TOOL] and n not in self.free_objects}
  # Restore the approved full map plus explicit operation-specific contact pairs.
  apply_map(r)
  for ex in self.exceptions:
   (a,i),(b,j)=tuple(ex);r.setCollisionActivePair(0,self.items[a],self.items[b],i,j)
  update(r)
  count=r.Collisions()
  pairs=[[a.Name(),b.Name(),i,j] for a,b,i,j in r.CollisionPairs()] if count else []
  seen={frozenset(((a,i),(b,j))) for a,b,i,j in pairs}
  if seen-self.baseline:
   apply_map(r);raise RuntimeError(('Full-scene prerequisite collision',self.label,pairs))
  def group(name,link):
   if name in self.free_objects:return name+':FREE_POSE_DIAGNOSIS'
   if name in self.axes and link>0:return name+':'+str(link)
   p=self.parents.get(name)
   while p:
    if p in self.free_objects:return p+':FREE_POSE_DIAGNOSIS'
    if p in self.axes:return p+':'+str(self.axis_dofs[p])
    p=self.parents.get(p)
   return 'FIXED'
  rows=[]
  for a,b,i,j,on,why in read('Integrated_Collision_Map.json')['rows']:
   if a not in self.items or b not in self.items:continue
   if why.startswith('Direct belt support'):
    for p in read('Infeed_Allocation.json'):
     if p['name'] in [a,b] and self.parents[p['name']]!=p['frame']:on=1
   if frozenset(((a,i),(b,j))) in self.exceptions:on=0
   ga,gb=group(a,i),group(b,j)
   if frozenset(((a,i),(b,j))) in seen and ga!=gb:
    apply_map(r);raise RuntimeError(('Baseline contact has relative motion; cannot omit it',a,b,ga,gb))
   rows.append([a,b,i,j,int(on and needs_dynamic_check(ga,gb)),ga,gb])
  r.setCollisionActivePairList([x[4] for x in rows],[self.items[x[0]] for x in rows],[self.items[x[1]] for x in rows],[x[2] for x in rows],[x[3] for x in rows])
  self.audit={'label':self.label,'axes':sorted(self.axes),'free_pose_objects':sorted(self.free_objects),'full_scene_prerequisite_collisions':count,'preserved_rigid_assembly_baseline_contacts':pairs,'enabled_pairs':sum(x[4] for x in rows),'rows':rows,'global_collision_on':True,'assumptions':'Only listed axes and explicit free-pose groups may change. Each pair with relative motion remains checked. Preserved contacts within one rigid group are reported separately and are not certified as valid assembly fits.'}
  dump('Scoped_Map_'+self.label+'.json',self.audit)
  print('SCOPED_MAP',self.label,self.audit['enabled_pairs'],flush=True)
  return self
 def __exit__(self,typ,value,tb):
  changed=[]
  try:
   for n,q in self.static_joints.items():
    if np.max(abs(np.array(self.items[n].Joints().list())-q))>1e-5:changed.append(n+' joints')
   for n,p in self.original_poses.items():
    o=self.items[n]
    if o.Parent().Name()!=self.parents[n] or np.max(abs(np.array(o.Pose().rows)-p))>1e-5:changed.append(n+' rigid relation')
   self.audit['invariant_violations']=changed;self.audit['exit_exception']=str(value) if value else None
   dump('Scoped_Map_'+self.label+'.json',self.audit)
  finally:apply_map(self.r)
  if changed:raise RuntimeError(('Scoped collision proof invalidated',changed))
  return False
