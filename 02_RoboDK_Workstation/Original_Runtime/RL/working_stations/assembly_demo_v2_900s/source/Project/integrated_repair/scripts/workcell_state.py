"""Atomic local state store shared by VS Code, GUI entry points and future RL adapters."""
import pathlib,json,time,threading,contextlib,msvcrt,os
from repair_common import ROOT
_mutex=threading.RLock()
class StateStore:
 def __init__(self,path=None):
  self.path=pathlib.Path(path or ROOT/'data/live_workcell_state.json');self.path.parent.mkdir(parents=True,exist_ok=True)
 @contextlib.contextmanager
 def transaction(self):
  with _mutex:
   lock=self.path.with_suffix('.lock')
   with open(lock,'a+b') as f:
    if f.tell()==0:f.write(b'0');f.flush()
    f.seek(0);msvcrt.locking(f.fileno(),msvcrt.LK_LOCK,1)
    try:
     data=json.loads(self.path.read_text(encoding='utf8')) if self.path.exists() else self.initial()
     try:
      yield data
     except BaseException:
      # Preserve a safety latch even when the operation that discovered it raises.
      if data.get('zone')=='ERROR_STOP':self._write(data)
      raise
     else:self._write(data)
    finally:f.seek(0);msvcrt.locking(f.fileno(),msvcrt.LK_UNLCK,1)
 @staticmethod
 def initial():return {'zone':'ZONE_FREE','owner':None,'token':None,'deadline':None,'queue':[],'error':None,'completed':[],'fastened':[],'product_finished':False,'events':[],'conveyor_permit':False}
 def _write(self,data):
  tmp=self.path.with_suffix('.tmp');tmp.write_text(json.dumps(data,ensure_ascii=False,indent=2),encoding='utf8');os.replace(tmp,self.path)
 def read(self):
  with self.transaction() as s:return json.loads(json.dumps(s))
 def event(self,s,event,**kw):s['events'].append({'timestamp':time.time(),'event':event,**kw});s['events']=s['events'][-2000:]
 def fail(self,reason):
  with self.transaction() as s:s['zone']='ERROR_STOP';s['error']=reason;self.event(s,'ERROR_STOP',reason=reason)
