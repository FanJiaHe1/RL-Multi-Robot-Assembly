import pathlib,json,math,sys,numpy as np
sys.dont_write_bytecode=True
import win32com.client,pythoncom
ROOT=pathlib.Path(__file__).resolve().parents[1]
def val(o,n,*a):
 v=getattr(o,n);return v(*a) if callable(v) and not hasattr(v,'_oleobj_') else v
sw=win32com.client.Dispatch('SldWorks.Application');sw.Visible=True
doc=sw.NewDocument(__import__('os').environ['SB_IAR_SW_TEMPLATE'],0,0.,0.);assert doc
null=win32com.client.VARIANT(pythoncom.VT_DISPATCH,None)
assert doc.Extension.SelectByID2('前视基准面','PLANE',0.,0.,0.,False,0,null,0)
sk=doc.SketchManager;sk.InsertSketch(True)
sk.CreateCircleByRadius(0.,0.,0.,.0315)
sk.CreateCircleByRadius(0.,0.,0.,.014)
holes=[]
for i in range(4):
 a=math.pi/4+i*math.pi/2;x=.025*math.cos(a);y=.025*math.sin(a);sk.CreateCircleByRadius(x,y,0.,.0033);holes.append({'purpose':'FR5 M6 clearance','x_mm':x*1000,'y_mm':y*1000,'diameter_mm':6.6})
for i in range(4):
 a=i*math.pi/2;x=.019*math.cos(a);y=.019*math.sin(a);sk.CreateCircleByRadius(x,y,0.,.00165);holes.append({'purpose':'M4 tap-drill concept; tapping/engagement not manufactured','x_mm':x*1000,'y_mm':y*1000,'diameter_mm':3.3})
sk.InsertSketch(True)
f=doc.FeatureManager.FeatureExtrusion2(True,False,False,0,0,.012,.012,False,False,False,False,0.,0.,False,False,False,False,True,True,True,0,0.,False);assert f
f.Name='Adapter_12mm_FR5_PCD50_to_Gripper_PCD38'
doc.ClearSelection2(True)
e=win32com.client.VARIANT(pythoncom.VT_BYREF|pythoncom.VT_I4,0);w=win32com.client.VARIANT(pythoncom.VT_BYREF|pythoncom.VT_I4,0)
native=ROOT/'cad/RA2_FR5_Adapter_Concept.SLDPRT';assert not native.exists()
ok=doc.Extension.SaveAs(str(native),0,3,null,e,w);assert ok,(e.value,w.value)
step=ROOT/'cad/RA2_FR5_Adapter_Concept.step';assert doc.Extension.SaveAs(str(step),0,3,null,e,w)
tris=[]
for body in doc.GetBodies2(0,True):
 for face in val(body,'GetFaces'):
  t=val(face,'GetTessTriangles',True)
  if t:tris.extend(np.asarray(t).reshape(-1,3).tolist())
v=np.asarray(tris)*1000;np.save(ROOT/'cad/RA2_FR5_Adapter_Concept.npy',v)
mp=val(doc.Extension,'CreateMassProperty');volume=float(mp.Volume);rho=2700.
out={'source_cad':str(native),'step':str(step),'diameter_mm':63,'bore_mm':28,'thickness_mm':12,'holes':holes,'volume_m3':volume,'mass_estimate_kg':volume*rho,'density_assumption_kg_m3':rho,'material_assumption':'Aluminium, exact grade unknown','native_bbox_mm':list(v.min(axis=0))+list(v.max(axis=0)),'manufacturer_source':'https://a.storyblok.com/f/298593/x/55d4c01644/fairino-product-catalogue.pdf','native_tool_mount_source':'Native_Mount_Surface_Audit.json','tool_rotation_deg':45,'gripper_native_mount_center_mm':[-75,0,-15.75],'tcp_candidate_before_mount_transform_mm':[0,0,105],'limitations':['Research concept, not manufacturing release','M6 socket-head counterbores and bolt access pending','M4 thread, pin location fit, tolerances, strength and dynamic load not verified','Mass excludes bolts and cables']}
(ROOT/'data/RA2_Adapter_Design.json').write_text(json.dumps(out,ensure_ascii=False,indent=2),encoding='utf8')
doc.ShowNamedView2('*等轴测',7);doc.ViewZoomtofit2();doc.Extension.SaveAs(str(ROOT/'evidence/SolidWorks_Adapter_Concept.png'),0,3,null,e,w)
print(json.dumps(out,ensure_ascii=False),flush=True)
