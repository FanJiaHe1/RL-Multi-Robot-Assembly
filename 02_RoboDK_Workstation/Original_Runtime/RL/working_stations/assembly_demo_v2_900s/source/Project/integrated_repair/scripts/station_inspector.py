import importlib.metadata
from repair_common import item,station
def snapshot(r):
 rows=[]
 for n in ['RA1_PiPER','RA2_FR5','RA3_PiPER']:
  o=item(r,n);lo,hi,_=o.JointLimits();rows.append({'name':n,'id':str(o.item),'base_frame':o.Parent().Name(),'base_world':o.PoseAbs().rows,'joints_deg':o.Joints().list(),'tcp':o.PoseTool().rows,'reference_frame':o.PoseFrame().rows,'lower_limits':lo.list(),'upper_limits':hi.list()})
 return {'station':station(r).Name(),'RoboDK_version':r.Version(),'Python_API_version':importlib.metadata.version('robodk'),'runmode':r.RunMode(),'robots':rows,'state':dict(r.getParams()),'test_scope':'Read-only localhost API session, no robot driver connection'}
