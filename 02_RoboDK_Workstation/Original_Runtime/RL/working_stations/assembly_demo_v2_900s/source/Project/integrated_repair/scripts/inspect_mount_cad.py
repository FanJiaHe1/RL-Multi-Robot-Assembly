import pathlib,json,sys
sys.dont_write_bytecode=True
import win32com.client,pythoncom
ROOT=pathlib.Path(__file__).resolve().parents[1]
def val(o,n,*a):
 v=getattr(o,n);return v(*a) if callable(v) and not hasattr(v,'_oleobj_') else v
sw=win32com.client.Dispatch('SldWorks.Application');sw.Visible=True
e=win32com.client.VARIANT(pythoncom.VT_BYREF|pythoncom.VT_I4,0);w=win32com.client.VARIANT(pythoncom.VT_BYREF|pythoncom.VT_I4,0)
assembly=sw.OpenDoc6(str(ROOT/'cad/RA2_Gripper_Input/新夹爪组件.SLDASM'),2,67,'',e,w)
assert assembly is not None,(e.value,w.value)
out={'revision':val(sw,'RevisionNumber'),'assembly_read_only':val(assembly,'IsOpenedReadOnly'),'open_errors':e.value,'open_warnings':w.value,'parts':[]}
for c in assembly.GetComponents(False):
 if not any(s in c.Name2 for s in ['夹爪延长杆','夹爪底板']):continue
 md=val(c,'GetModelDoc2')
 if not md:continue
 md.SetReadOnlyState(True)
 row={'component':c.Name2,'path':val(c,'GetPathName'),'transform':list(c.Transform2.ArrayData),'read_only':val(md,'IsOpenedReadOnly'),'cylinders':[],'planes':[]}
 for b in md.GetBodies2(0,True) or []:
  for face in val(b,'GetFaces') or []:
   surf=val(face,'GetSurface')
   if val(surf,'IsCylinder'):row['cylinders'].append({'params':list(val(surf,'CylinderParams')),'area':val(face,'GetArea'),'box':list(val(face,'GetBox'))})
   if val(surf,'IsPlane'):row['planes'].append({'params':list(val(surf,'PlaneParams')),'area':val(face,'GetArea'),'box':list(val(face,'GetBox'))})
 out['parts'].append(row)
(ROOT/'data/Native_Mount_Surface_Audit.json').write_text(json.dumps(out,ensure_ascii=False,indent=2),encoding='utf8')
print(json.dumps(out,ensure_ascii=False),flush=True)
