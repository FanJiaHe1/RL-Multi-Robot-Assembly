"""Offline orchestration gate. No unvalidated assembly or reset motion is dispatched.

The relocated cell has no validated full-operation registry yet. Inspection is
usable; motion requests return an explicit blocker until geometry is verified.
"""
import json
from repair_common import ROOT, STATION
from workcell_state import StateStore

def sequence():
 return json.loads((ROOT/'config/assembly_sequence.yaml').read_text(encoding='utf8'))

def next_operation(state):
 completed=set(state.get('completed',[]))
 return next((s for s in sequence()['stages'] if s['id'] not in completed),None)

def execute_next_verified_operation(r,state=None):
 state=state or StateStore();current=state.read();op=next_operation(current)
 if current['zone']=='ERROR_STOP':return {'blocked':True,'completed':False,'reason':current['error']}
 if op is None:
  return {'blocked':True,'completed':False,'reason':'Output transfer requires verified finished-product payload and complete fastening inventory'}
 if op['geometry_path_status']!='PASS':
  return {'blocked':True,'completed':False,'operation':op['id'],'reason':'Relocated-cell grip, transport, release and collision paths are not validated'}
 # A motion-only path must never be recorded as an assembled/fastened product.
 return {'blocked':True,'completed':False,'operation':op['id'],'reason':'Full operation dispatcher is pending validated attach/detach and fastening records'}

def reset_station(r):
 """Fail closed until a complete post-repair reset checkpoint has been tested."""
 raise RuntimeError('RESET_NOT_VALIDATED: reopen Group14_3Robot_Repaired.rdk; copied legacy Cell_Reset_State.json belongs to the previous layout')

if __name__=='__main__':
 state=StateStore().read()
 print(json.dumps({'station':STATION,'state':state,'next_operation':next_operation(state),'motion_authorized':False},ensure_ascii=False,indent=2))
