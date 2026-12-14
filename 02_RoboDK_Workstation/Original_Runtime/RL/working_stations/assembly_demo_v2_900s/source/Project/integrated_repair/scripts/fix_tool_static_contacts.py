from repair_common import *
r=connect();r.Render(False);changes=[]
# The lone unnamed item is a proven copy of this session's adapter left at the
# origin by the interrupted AddShape call. It is not a product component.
duplicate=r.Item('图形',ITEM_TYPE_OBJECT)
if duplicate.Valid():
 p,_=duplicate.GetPoints(FEATURE_OBJECT_MESH,0);v=np.asarray(p)[:,:3];source=np.load(ROOT/'cad/RA2_FR5_Adapter_Concept.npy')
 assert v.shape==source.shape and np.max(abs(v-source))<.001
 assert duplicate.Parent().item==station(r).item
 assert not any(x['name']=='图形' for x in read('Station_Inventory_Before.json')['items'])
 changes.append({'object':'图形','action':'Removed own abandoned duplicate adapter','vertices':len(v),'max_native_difference_mm':float(np.max(abs(v-source)))})
 duplicate.Delete()
# Machine two opposite windows in the conceptual selector collar. The moving
# detent heads retain their intended placement; housing overlap is removed.
z=[278.78177643,283.58177643,288.98177643,293.78177643];angles=np.linspace(0,2*pi,49);tri=[]
faces=[(0,1,3),(0,3,2),(4,6,7),(4,7,5),(0,4,5),(0,5,1),(2,3,7),(2,7,6),(0,2,6),(0,6,4),(1,5,7),(1,7,3)]
for k in range(3):
 for a,b in zip(angles[:-1],angles[1:]):
  mid=(a+b)/2
  if k==1 and abs(math.sin(mid))<math.sin(math.radians(15)):continue
  p=np.array([[rad*math.cos(t),rad*math.sin(t),h] for h in [z[k],z[k+1]] for t in [a,b] for rad in [5.5,8.]])
  tri.extend(p[list(ids)] for ids in faces)
vertices=np.vstack(tri);housing=item(r,'Adaptive_Bit_Selector_Housing_CONCEPT')
r.AddShape(Mat(vertices.tolist()).tr(),housing,True);housing.setColor([.35,.4,.48,1])
changes.append({'object':housing.Name(),'action':'Two through-wall detent clearance windows; angular half-width15deg; axial window5.4mm','pin_dimensions_mm':[3,3,5],'nominal_axial_clearance_each_side_mm':.2,'lock_strength_and_actuation_verified':False})
dump('Static_Tool_Contact_Repairs.json',changes);r.Save(str(ROOT/'Group14_3Robot_Repaired.rdk'),station(r));print('STATIC_TOOL_GEOMETRY_REPAIRED',changes,flush=True);r.Disconnect()
