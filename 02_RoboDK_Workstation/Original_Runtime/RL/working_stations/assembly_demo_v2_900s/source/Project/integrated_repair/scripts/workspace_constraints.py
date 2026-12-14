"""Conservative full-body bounds, including every attached tool and carried item."""
from repair_common import *
class WorkspaceConstraints:
 def __init__(self,r):
  self.r=r;self.config=json.loads((ROOT/'config/safety_zones.yaml').read_text(encoding='utf8'))
  self.zones={z['name']:z for z in self.config['zones']};self.margin=self.config['geometry_margin_mm']
  self.homes=read('Safe_Home_Probe.json')['selected']
  if not self.homes:raise RuntimeError('No verified safe waiting state')
 def bodies(self,robot):
  out=[];stack=[robot]
  while stack:
   x=stack.pop();stack.extend(x.Childs())
   if x.Type() in [ITEM_TYPE_ROBOT,ITEM_TYPE_TOOL,ITEM_TYPE_OBJECT] and not x.Name().startswith(('SafetyZone_','Envelope_VisualRotationMarker_')):out.append(x)
  return out
 def shared_intersections(self,robot):
  hits=[]
  for obj in self.bodies(robot):
   box=obj.setParam('BoundingBox')
   if not max(box['size']):continue
   lo=np.array(box['min'])-self.margin;hi=np.array(box['max'])+self.margin
   for name in ['Central_Assembly_Zone','Conveyor_Transfer_Zone']:
    zone=self.zones[name];a=np.array(zone['center_mm'])-np.array(zone['size_mm'])/2;b=np.array(zone['center_mm'])+np.array(zone['size_mm'])/2
    if np.all(hi>=a) and np.all(lo<=b):hits.append({'body':obj.Name(),'zone':name,'bbox':box})
  return hits
 def safe_waiting(self):
  self.r.Update();out={};proof={}
  for key,name in [('RA1','RA1_PiPER'),('RA2','RA2_FR5'),('RA3','RA3_PiPER')]:
   rb=item(self.r,name);hits=self.shared_intersections(rb);joint_error=float(np.max(abs(np.array(rb.Joints().list())-self.homes[name])))
   out[key]=not hits and joint_error<.1;proof[key]={'at_verified_home':joint_error<.1,'joint_error_deg':joint_error,'full_geometry_intersections':hits}
  return out,proof
