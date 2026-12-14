"""FK-constrained joint playback, with explicit sampled collision evidence."""
from .common import *
import math
from .parameters import MODEL

reference=module('assembly_demo_piper_reference',REV3/'model_reference'/'kinematics.py')
strict=module('assembly_demo_rev3_math',REV3/'phase3_common.py')

def interp_pose(a,b,u):
    aa=np.array(a.rows);bb=np.array(b.rows);rel=aa[:3,:3].T@bb[:3,:3]
    theta=math.acos(float(np.clip((np.trace(rel)-1)/2,-1,1)))
    if theta<1e-9:rr=np.eye(3)
    else:
        axis=np.array([rel[2,1]-rel[1,2],rel[0,2]-rel[2,0],rel[1,0]-rel[0,1]])
        if abs(theta-math.pi)<1e-5:
            values,vectors=np.linalg.eigh((rel+rel.T)/2);axis=vectors[:,np.argmax(values)]
        else:axis/=2*math.sin(theta)
        x,y,z=axis;K=np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
        rr=np.eye(3)+math.sin(theta*u)*K+(1-math.cos(theta*u))*(K@K)
    out=np.eye(4);out[:3,:3]=aa[:3,:3]@rr;out[:3,3]=(1-u)*aa[:3,3]+u*bb[:3,3]
    return Mat(out.tolist())

class LocalFK:
    def __init__(self,rb):self.rb=rb
    def JointLimits(self):return self.rb.JointLimits()
    def SolveFK(self,q):return Mat(reference.urdf_fk(q).tolist())

class NumericalRobot:
    def __init__(self,rb):
        self.rb=rb;self.base=rb.PoseAbs();self.tool=rb.PoseTool()
        self.local=LocalFK(rb) if 'PiPER' in rb.Name() else rb
        self.solver=strict.FKVerifiedIK(self.local)
        self.lo,self.hi,_=rb.JointLimits();self.lo=np.array(self.lo.list());self.hi=np.array(self.hi.list())
        self.native_ok='PiPER' not in rb.Name()
    def fk(self,q):return self.base*self.local.SolveFK(q)*self.tool
    def solve(self,target,seed,multistart=False):
        flange=invH(self.base)*target*invH(self.tool)
        if self.native_ok:
            raw=np.array(self.rb.SolveIK_All(flange).rows)
            candidates=[] if not raw.size else [q[:6] for q in raw.T if len(q)>=6 and np.all(q[:6]>=self.lo) and np.all(q[:6]<=self.hi)]
            candidates.sort(key=lambda q:np.linalg.norm(q-np.array(seed)))
            for q in candidates:
                if max(pose_error(target,self.fk(q.tolist())))<.01:return q.tolist()
        seeds=[seed]
        if multistart:
            seeds += [[s,140,-90,0,30,0] for s in [-140,-90,-30,30,90,140]]
            seeds += [[s,70,-100,0,45,0] for s in [-120,0,120]]
            azimuth=math.degrees(math.atan2(flange[1,3],flange[0,3]))
            for shoulder in [60,120,170]:
                for elbow in [-40,-100,-160]:
                    for wrist in [-55,55]:seeds.append([azimuth,shoulder,elbow,0,wrist,0])
        for q in seeds:
            try:return self.solver.solve_flange(flange,q)[0]
            except Exception:pass
        raise RuntimeError('NO_NUMERICAL_IK '+self.rb.Name()+' '+str(target.Pos()))
    def linear(self,start_q,target,step_mm=3,step_deg=2):
        first=self.fk(start_q);pe,ae=pose_error(first,target)
        n=max(2,math.ceil(pe/step_mm)+1,math.ceil(ae/step_deg)+1)
        output=[list(start_q)];max_error=0
        for u in np.linspace(0,1,n)[1:]:
            pose=interp_pose(first,target,float(u));q=self.solve(pose,output[-1])
            if max(abs(np.array(q)-output[-1]))>15:raise RuntimeError('JOINT_BRANCH_DISCONTINUITY')
            max_error=max(max_error,pose_error(pose,self.fk(q))[0]);output.append(q)
        return output,{'position_error_mm':max_error,'linear_sample_mm':pe/(n-1),'orientation_sample_deg':ae/(n-1)}

def duration(distance,speed,acceleration):
    """Quintic interpolation bound: max f'=1.875, max |f''|=5.774."""
    return max(.04,1.875*abs(distance)/speed,math.sqrt(5.774*abs(distance)/acceleration))

def timed_path(qs,cartesian_length=0,approach=False):
    qs=np.asarray(qs);travel=np.sum(np.abs(np.diff(qs,axis=0)),axis=0)
    speed=MODEL['joint_reference_speed_deg_s']*MODEL['speed_override'];acc=MODEL['joint_acceleration_deg_s2']
    t=duration(float(max(travel)),speed,acc)
    tangents=path_tangents(qs);n=len(qs)-1;d1=d2=0.
    for i in range(n):
        a,b=qs[i],qs[i+1];m0,m1=tangents[i],tangents[i+1]
        for u in [0,.25,.5,.75,1]:
            first=(6*u*u-6*u)*a+(3*u*u-4*u+1)*m0+(-6*u*u+6*u)*b+(3*u*u-2*u)*m1
            second=(12*u-6)*a+(6*u-4)*m0+(-12*u+6)*b+(6*u-2)*m1
            d1=max(d1,float(max(abs(first)))*n);d2=max(d2,float(max(abs(second)))*n*n)
    t=max(t,1.875*d1/speed,math.sqrt((3.516*d2+5.774*d1)/acc))
    if cartesian_length:t=max(t,duration(cartesian_length,MODEL['approach_reference_speed_mm_s' if approach else 'transfer_reference_speed_mm_s']*MODEL['speed_override'],MODEL['linear_acceleration_mm_s2']))
    return t

def joint_samples(q0,q1,step_deg=2):
    n=max(2,math.ceil(float(max(abs(np.array(q1)-q0)))/step_deg)+1)
    return np.linspace(q0,q1,n).tolist()

def path_tangents(qs):
    qs=np.asarray(qs);d=np.diff(qs,axis=0);m=np.zeros_like(qs)
    m[0]=d[0];m[-1]=d[-1]
    if len(qs)>2:
        same=d[:-1]*d[1:]>0
        mid=np.zeros_like(d[:-1]);np.divide(2*d[:-1]*d[1:],d[:-1]+d[1:],out=mid,where=same)
        m[1:-1]=mid
    return m

def interpolate_samples(qs,u,tangents=None):
    # Continuous joint interpolation; smooth zero-velocity/acceleration endpoints.
    s=10*u**3-15*u**4+6*u**5
    v=s*(len(qs)-1);i=min(len(qs)-2,int(v));f=v-i
    tangents=path_tangents(qs) if tangents is None else tangents
    return ((2*f**3-3*f*f+1)*np.asarray(qs[i])+(f**3-2*f*f+f)*tangents[i]+(-2*f**3+3*f*f)*np.asarray(qs[i+1])+(f**3-f*f)*tangents[i+1]).tolist()
