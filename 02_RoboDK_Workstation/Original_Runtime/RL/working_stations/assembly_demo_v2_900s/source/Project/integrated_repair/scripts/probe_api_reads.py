import json,time,pathlib,sys
from robodk.robolink import *
rows=[]
for variant in ['item_name','active_name','run_item_name','run_active_name','list_then_active_name']:
 r=Robolink(port=20500);r.TIMEOUT=4;r.COM.settimeout(4);start=time.perf_counter();row={'case':variant}
 try:
  if variant.startswith('run'):row['runmode']=r.RunMode()
  if variant.startswith('list'):row['stations']=r.ItemList(ITEM_TYPE_STATION,True)
  s=r.ActiveStation() if 'active' in variant else r.Item('Group14_3Robot_Repaired',ITEM_TYPE_STATION)
  row['id']=s.item;row['name']=s.Name();row['status']='PASS'
 except Exception as e:row['status']='FAIL';row['error']=repr(e)
 finally:r.Disconnect();row['seconds']=time.perf_counter()-start;rows.append(row);print(json.dumps(row),flush=True)
(pathlib.Path(__file__).resolve().parents[1]/'data'/('API_Read_Probe_'+(sys.argv[1] if len(sys.argv)>1 else '5_6_8')+'.json')).write_text(json.dumps(rows,indent=2),encoding='utf8')
