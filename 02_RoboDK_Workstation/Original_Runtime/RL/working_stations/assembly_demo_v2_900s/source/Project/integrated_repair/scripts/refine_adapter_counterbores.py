import pathlib,json,math,sys,numpy as np
sys.dont_write_bytecode=True
import win32com.client,pythoncom
ROOT=pathlib.Path(__file__).resolve().parents[1]
def val(o,n,*a):
 v=getattr(o,n);return v(*a) if callable(v) and not hasattr(v,'_oleobj_') else v
sw=win32com.client.Dispatch('SldWorks.Application')
e=win32com.client.VARIANT(pythoncom.VT_BYREF|pythoncom.VT_I4,0);w=win32com.client.VARIANT(pythoncom.VT_BYREF|pythoncom.VT_I4,0);null=win32com.client.VARIANT(pythoncom.VT_DISPATCH,None)
doc=sw.OpenDoc6(str(ROOT/'cad/RA2_FR5_Adapter_Concept.SLDPRT'),1,1,'',e,w);assert doc
old=float(val(doc.Extension,'CreateMassProperty').Volume)
if doc.SketchManager.ActiveSketch is not None:doc.SketchManager.InsertSketch(True)
doc.ClearSelection2(True)
selected=doc.Extension.SelectByID2('','FACE',.022,.022,.012,False,0,null,0);assert selected,'Top face not selected'
sk=doc.SketchManager;sk.InsertSketch(True);active=sk.ActiveSketch;T=list(active.ModelToSketchTransform.ArrayData);rot=np.asarray(T[:9]).reshape(3,3).T;shift=np.array(T[9:12])
for i in range(4):
 a=math.pi/4+i*math.pi/2;xyz=(rot@np.array([.025*math.cos(a),.025*math.sin(a),.012])+shift).tolist();sk.CreateCircleByRadius(*xyz,.0055)
sk.InsertSketch(True)
cut=doc.FeatureManager.FeatureCut(True,False,False,0,0,.0065,.0065,False,False,False,False,0.,0.,False,False,False,False,False,True,True);assert cut,'Counterbore cut failed'
cut.Name='M6_Head_Clearance_D11_Depth6_5'
new=float(val(doc.Extension,'CreateMassProperty').Volume);expected=4*math.pi*(.0055**2-.0033**2)*.0065
assert abs((old-new)-expected)<1e-9,(old,new,expected)
for fn in ['RA2_FR5_Adapter_Concept.SLDPRT','RA2_FR5_Adapter_Concept.step']:
 assert doc.Extension.SaveAs(str(ROOT/'cad'/fn),0,3,null,e,w),(fn,e.value,w.value)
tri=[]
for b in doc.GetBodies2(0,True):
 for f in val(b,'GetFaces'):
  t=val(f,'GetTessTriangles',True)
  if t:tri.extend(np.asarray(t).reshape(-1,3).tolist())
np.save(ROOT/'cad/RA2_FR5_Adapter_Concept.npy',np.asarray(tri)*1000)
p=ROOT/'data/RA2_Adapter_Design.json';d=json.loads(p.read_text(encoding='utf8'));d.update(volume_m3=new,mass_estimate_kg=new*2700,counterbores={'diameter_mm':11,'depth_mm':6.5,'remaining_web_to_M4_drill_mm':float(math.sqrt(25**2+19**2-2*25*19*math.cos(math.pi/4))-5.5-1.65),'volume_check_error_m3':abs((old-new)-expected)},bolt_access='M6 heads recessed before gripper mount; verify selected bolt length for <=8mm thread entry into manufacturer flange');d['limitations'].remove('M6 socket-head counterbores and bolt access pending');d['limitations'].append('Bolt catalogue lengths, tightening access and pin fit need mechanical release');p.write_text(json.dumps(d,ensure_ascii=False,indent=2),encoding='utf8');doc.ShowNamedView2('*等轴测',7);doc.ViewZoomtofit2();doc.Extension.SaveAs(str(ROOT/'evidence/SolidWorks_Adapter_Concept.png'),0,3,null,e,w)
print('ADAPTER_COUNTERBORES',d['mass_estimate_kg'],d['counterbores'],flush=True)
