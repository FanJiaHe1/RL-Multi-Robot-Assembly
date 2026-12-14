"""One conservative shared-space lease, ordered by explicit priority and FIFO.
Expiry latches ERROR_STOP. It never frees a possibly occupied zone automatically.
"""
import time,uuid
from workcell_state import StateStore
class ZoneScheduler:
 PRIORITY={'RA3':0,'RA2':10,'RA1':20}
 def __init__(self,store=None,clock=time.time):self.store=store or StateStore();self.clock=clock
 def _timeout(self,s):
  now=self.clock()
  if s['owner'] and s['deadline'] is not None and now>s['deadline']:s['zone']='ERROR_STOP';s['error']='ZONE_LEASE_EXPIRED'
  for row in s['queue']:
   if now>row['request_deadline']:row['expired']=True
  s['queue']=[q for q in s['queue'] if not q.get('expired')]
 def submit(self,robot,timeout=30,eligible=True):
  if robot not in self.PRIORITY:raise ValueError('Unknown robot')
  if not eligible:raise RuntimeError('Assembly/fastening prerequisites not met')
  token=uuid.uuid4().hex
  with self.store.transaction() as s:
   self._timeout(s)
   if s['zone']=='ERROR_STOP':raise RuntimeError(s['error'])
   if s['owner']==robot or any(q['robot']==robot for q in s['queue']):raise RuntimeError('Duplicate request / reentrant zone acquisition refused')
   s['queue'].append({'robot':robot,'token':token,'priority':self.PRIORITY[robot],'requested':self.clock(),'request_deadline':self.clock()+timeout})
   self.store.event(s,'REQUEST',robot=robot,token=token)
  return token
 def grant(self,safe_waiting,lease_seconds=120):
  with self.store.transaction() as s:
   self._timeout(s)
   if s['zone']=='ERROR_STOP':return None
   if s['owner'] or not s['queue']:return None
   winner=min(s['queue'],key=lambda q:(q['priority'],q['requested'],q['token']))
   if not all(safe_waiting.get(n,False) for n in self.PRIORITY if n!=winner['robot']):return None
   s['queue'].remove(winner);s.update(zone='ZONE_RESERVED_'+winner['robot'],owner=winner['robot'],token=winner['token'],deadline=self.clock()+lease_seconds)
   self.store.event(s,'GRANTED',robot=winner['robot'],token=winner['token']);return winner
 def verify(self,robot,token):
  with self.store.transaction() as s:
   self._timeout(s)
   ok=s['zone']=='ZONE_RESERVED_'+robot and s['owner']==robot and s['token']==token
  if not ok:raise RuntimeError('Zone not reserved or expired')
 def heartbeat(self,robot,token,lease_seconds=120):
  with self.store.transaction() as s:
   self._timeout(s)
   if s['owner']!=robot or s['token']!=token or s['zone']!='ZONE_RESERVED_'+robot:raise RuntimeError('Lease changed or expired')
   s['deadline']=self.clock()+lease_seconds
 def release(self,robot,token,envelope_clear):
  with self.store.transaction() as s:
   self._timeout(s)
   if s['token']!=token or s['owner']!=robot or s['zone'] not in ['ZONE_RELEASE_PENDING','ZONE_RESERVED_'+robot]:raise RuntimeError('Lease changed')
   s['zone']='ZONE_RELEASE_PENDING';self.store.event(s,'RELEASE_PENDING',robot=robot)
   if not envelope_clear:self.store.event(s,'RELEASE_REFUSED',robot=robot);return False
   s.update(zone='ZONE_FREE',owner=None,token=None,deadline=None);self.store.event(s,'RELEASED',robot=robot);return True
 def recover(self,all_envelopes_clear,all_programs_stopped,reset_confirmed):
  if not (all_envelopes_clear and all_programs_stopped and reset_confirmed):raise RuntimeError('Recovery conditions incomplete')
  with self.store.transaction() as s:s.update(zone='ZONE_FREE',owner=None,token=None,deadline=None,queue=[],error=None);self.store.event(s,'RECOVERED')
 def conveyor_allowed(self,previous_operation_complete,robot_clear,part_detached):
  with self.store.transaction() as s:
   self._timeout(s)
   return s['zone']=='ZONE_FREE' and not s['error'] and previous_operation_complete and robot_clear and part_detached
