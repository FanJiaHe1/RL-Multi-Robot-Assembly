"""Sampled forward/backward path-speed profile, preserving the cubic geometry.

Joint 70 deg/s, TCP 35/210 mm/s, accelerations 180 deg/s² and 300 mm/s².
Half the acceleration budget initially goes to curvature and half to tangential
acceleration; an independent dense evaluation then scales time if necessary.
This is numerical course-model evidence, not a continuous safety certificate.
"""
import math
import numpy as np
from .trajectory import path_tangents

def curve(qs,s):
    q=np.asarray(qs,float);m=path_tangents(q);n=len(q)-1
    s=np.asarray(s);i=np.minimum(n-1,np.maximum(0,s.astype(int)));f=(s-i)[:,None]
    a,b=q[i],q[i+1];c,d=m[i],m[i+1]
    x=(2*f**3-3*f*f+1)*a+(f**3-2*f*f+f)*c+(-2*f**3+3*f*f)*b+(f**3-f*f)*d
    dx=(6*f*f-6*f)*a+(3*f*f-4*f+1)*c+(-6*f*f+6*f)*b+(3*f*f-2*f)*d
    ddx=(12*f-6)*a+(6*f-4)*c+(-12*f+6)*b+(6*f-2)*d
    return x,dx,ddx

def sample_profile(profile,elapsed):
    ts=np.asarray(profile['times']);ss=np.asarray(profile['s']);vs=np.asarray(profile['v'])
    elapsed=np.clip(np.asarray(elapsed),0,ts[-1]);i=np.minimum(len(ts)-2,np.searchsorted(ts,elapsed,side='right')-1);i=np.maximum(0,i)
    dt=elapsed-ts[i];acc=(vs[i+1]-vs[i])/(ts[i+1]-ts[i])
    return ss[i]+vs[i]*dt+.5*acc*dt*dt,vs[i]+acc*dt,acc

def audit(qs,tcp,profile,near=False,turns=0,subdivisions=7):
    ts=np.asarray(profile['times']);t=np.unique(np.r_[ts,((ts[:-1,None]+np.diff(ts)[:,None]*np.linspace(.001,.999,subdivisions))).ravel()])
    s,v,a=sample_profile(profile,t);_,dq,ddq=curve(qs,s);_,dp,ddp=curve(tcp,s)
    joint_v=float(np.max(np.abs(dq*v[:,None])));joint_a=float(np.max(np.abs(ddq*v[:,None]**2+dq*a[:,None])))
    tcp_v=float(np.max(np.linalg.norm(dp*v[:,None],axis=1)));tcp_a=float(np.max(np.linalg.norm(ddp*v[:,None]**2+dp*a[:,None],axis=1)))
    rpm=float(np.max(v))*abs(turns)/(len(qs)-1)*60
    return {'joint_peak_deg_s':joint_v,'joint_peak_deg_s2':joint_a,'tcp_peak_mm_s':tcp_v,'tcp_peak_mm_s2':tcp_a,'spindle_peak_rpm':rpm,
        'velocity_ratio':max(joint_v/70,tcp_v/(35 if near else 210),rpm/420),'acceleration_ratio':max(joint_a/180,tcp_a/300),'samples':len(t)}

def make_profile(qs,tcp,near=False,turns=0):
    n=len(qs)-1;s=np.linspace(0,n,max(33,n*8+1));ds=s[1]-s[0]
    _,dq,ddq=curve(qs,s);_,dp,ddp=curve(tcp,s)
    q1=np.maximum(1e-9,np.max(abs(dq),axis=1));q2=np.maximum(1e-9,np.max(abs(ddq),axis=1))
    p1=np.maximum(1e-9,np.linalg.norm(dp,axis=1));p2=np.maximum(1e-9,np.linalg.norm(ddp,axis=1))
    limit=np.minimum.reduce([70/q1,(35 if near else 210)/p1,np.sqrt(90/q2),np.sqrt(150/p2)])
    if turns:limit=np.minimum(limit,(420/60)*n/abs(turns))
    acceleration=np.minimum(90/q1,150/p1)
    # Both directions enforce the stricter acceleration at each cell boundary.
    edge=np.minimum(acceleration[:-1],acceleration[1:]);v=limit.copy();v[0]=v[-1]=0
    for i in range(len(v)-1):v[i+1]=min(v[i+1],math.sqrt(v[i]**2+2*edge[i]*ds))
    for i in range(len(v)-2,-1,-1):v[i]=min(v[i],math.sqrt(v[i+1]**2+2*edge[i]*ds))
    dt=2*ds/np.maximum(1e-12,v[:-1]+v[1:]);times=np.r_[0,np.cumsum(dt)]
    profile={'times':times.tolist(),'s':s.tolist(),'v':v.tolist(),'method':'sampled_forward_backward_v1'}
    check=audit(qs,tcp,profile,near,turns)
    scale=max(1,check['velocity_ratio'],math.sqrt(check['acceleration_ratio']))*1.015
    profile['times']=(times*scale).tolist();profile['v']=(v/scale).tolist()
    profile['audit']=audit(qs,tcp,profile,near,turns,subdivisions=13)
    if profile['audit']['velocity_ratio']>1.001 or profile['audit']['acceleration_ratio']>1.001:raise RuntimeError('Speed profile failed independent audit')
    return profile

def joint_at(op,u):
    profile=op['time_profile'];s,_,_=sample_profile(profile,[float(u)*op['duration_s']])
    return curve(op['qs'],s)[0][0].tolist(),float(s[0]/(len(op['qs'])-1))
