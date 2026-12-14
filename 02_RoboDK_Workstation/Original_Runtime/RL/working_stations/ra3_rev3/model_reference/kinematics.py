import pathlib,json,math,xml.etree.ElementTree as ET,numpy as np
from robodk.robomath import *
P=pathlib.Path(__file__).parent;W=P.parent;E=W/'evidence';F=P/'Data'
tree=ET.parse(F/'piper_description.urdf').getroot();origins=[];limits=[]
for j in tree.findall('joint'):
 if j.get('type')!='revolute':continue
 o=j.find('origin');xyz=np.array([float(x)*1000 for x in o.get('xyz').split()]);r,p,y=[float(x) for x in o.get('rpy').split()]
 origins.append(np.array((transl(*xyz)*rotz(y)*roty(p)*rotx(r)).rows));lim=j.find('limit');limits.append([math.degrees(float(lim.get(k))) for k in ['lower','upper']])
limits=np.array(limits)
def rz(a):return np.array(rotz(a).rows)
def urdf_fk(q,all_links=False):
 a=np.eye(4);out=[a.copy()]
 for o,x in zip(origins,q):a=a@o@rz(math.radians(float(x)));out.append(a.copy())
 return out if all_links else a
def native_mesh(i):
 name='base_link' if i==0 else 'link%d'%i;raw=(F/'meshes'/(name+'.stl')).read_bytes();n=int.from_bytes(raw[80:84],'little');assert len(raw)==84+n*50
 dt=np.dtype([('normal','<f4',(3,)),('vertices','<f4',(3,3)),('attr','<u2')]);return np.frombuffer(raw,dt,n,84)['vertices'].reshape(-1,3).astype(float)*1000

def _solve_ik_once(target,seed):
 target=np.asarray(target,dtype=float)
 def residual(q):
  got=urdf_fk(q)
  rot=target[:3,:3].T@got[:3,:3];angle=math.acos(float(np.clip((np.trace(rot)-1)/2,-1,1)));v=np.array([rot[2,1]-rot[1,2],rot[0,2]-rot[2,0],rot[1,0]-rot[0,1]])
  rv=v*.5 if angle<1e-7 else v*(angle/(2*math.sin(angle)))
  return np.r_[got[:3,3]-target[:3,3],rv*200]
 q=np.clip(np.asarray(seed,dtype=float),limits[:,0]+1e-7,limits[:,1]-1e-7)
 for iteration in range(160):
  e=residual(q)
  if np.max(abs(e))<1e-5:return q
  J=np.column_stack([(residual(q+np.eye(6)[j]*.001)-e)/.001 for j in range(6)])
  best=None
  for damping in [1e-6,.001,.1,1,10]:
   step=np.linalg.solve(J.T@J+np.eye(6)*damping,-J.T@e);step*=min(1,10/max(np.max(abs(step)),1e-9))
   for ratio in [1,.5,.25,.125,.0625]:
    trial=np.clip(q+ratio*step,limits[:,0]+1e-8,limits[:,1]-1e-8)
    if np.linalg.norm(residual(trial))<np.linalg.norm(e):best=trial;break
   if best is not None:break
  if best is None:return None
  q=best
 return None

def solve_ik(target,seed):
 for delta in [np.zeros(6),np.array([0,0,0,15,15,-15]),np.array([0,0,0,-15,-15,15])]:
  q=_solve_ik_once(target,np.asarray(seed)+delta)
  if q is not None:return q
 return None
def derive_mdh():
 A=urdf_fk([0]*6,True)[1:];frames=[]
 for i,a in enumerate(A):
  z=a[:3,2];o=a[:3,3]
  if i<5:
   z2=A[i+1][:3,2];o2=A[i+1][:3,3];cross=np.cross(z,z2)
   if np.linalg.norm(cross)<1e-6:
    point=o;v=o2-o-z*np.dot(z,o2-o);x=v/np.linalg.norm(v) if np.linalg.norm(v)>1e-7 else a[:3,0]
   else:
    coef=np.linalg.lstsq(np.column_stack([z,-z2]),o2-o,rcond=None)[0];point=o+coef[0]*z;gap=o2+coef[1]*z2-point;x=gap/np.linalg.norm(gap) if np.linalg.norm(gap)>1e-6 else cross/np.linalg.norm(cross)
  else:point=o;x=a[:3,0]
  x=x-z*np.dot(x,z);x/=np.linalg.norm(x);y=np.cross(z,x);T=np.eye(4);T[:3,:3]=np.column_stack([x,y,z]);T[:3,3]=point;frames.append(T)
 base=frames[0].copy();base[:3,3]=0;table=[];prev=base
 for T in frames:
  rel=np.linalg.inv(prev)@T;alpha=math.atan2(-rel[1,2],rel[2,2]);theta=math.atan2(-rel[0,1],rel[0,0]);a=rel[0,3];d=float(rel[:3,3]@np.array([0,-math.sin(alpha),math.cos(alpha)]));row=[alpha,a,d,theta]
  check=np.array(dhm(*row).rows);assert np.max(abs(check-rel))<1e-5,np.max(abs(check-rel));table.append(row);prev=T
 tool=np.linalg.inv(frames[-1])@A[-1]
 def fk(q):
  T=base.copy()
  for row,angle in zip(table,q):r=list(row);r[3]+=math.radians(angle);T=T@np.array(dhm(*r).rows)
  return T@tool
 rng=np.random.default_rng(14);tests=[]
 for q in [np.zeros(6),*rng.uniform(limits[:,0],limits[:,1],(25,6))]:
  error=float(np.max(np.abs(fk(q)-urdf_fk(q))));tests.append(error);assert error<1e-5,error
 report={'DHM_order_internal':['alpha_rad','a_mm','d_mm','theta_rad'],'DHM':table,'base':base.tolist(),'tool':tool.tolist(),'limits_deg':limits.tolist(),'gauge_frames_zero':frames,'max_mathematical_FK_error':max(tests)}
 report['gauge_frames_zero']=[x.tolist() for x in frames];return report
if __name__=='__main__':
 r=derive_mdh();(E/'PiPER_DHM_Derivation.json').write_text(json.dumps(r,indent=2),encoding='utf8');print('DHM',[[math.degrees(a),b,math.degrees(t),d] for a,b,d,t in r['DHM']]);print('MAX_ERROR',r['max_mathematical_FK_error'])
