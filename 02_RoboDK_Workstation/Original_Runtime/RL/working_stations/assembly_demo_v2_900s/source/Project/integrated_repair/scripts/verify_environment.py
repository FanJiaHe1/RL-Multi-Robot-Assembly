"""Read-only local API and file checks. No moves, reparenting or driver calls."""
import pathlib,sys,json,importlib.metadata,hashlib
sys.dont_write_bytecode=True
from repair_common import ROOT,connect,item,station,CFG
required=['Group14_3Robot_Repaired.rdk','data/FR5_Finished_With_Screws_Transfer_Completed.rdk','data/Integrated_Collision_Map.json','data/Final_CAD_Poses.json','data/External_Screw_Inventory.json','scripts/scoped_collision_map.py','scripts/validate_fr5_base_transfer.py','scripts/validate_finished_with_screws_transfer.py','config/robots.yaml','config/frames.yaml']
assert all((ROOT/x).is_file() for x in required),'Required files missing'
r=connect()
try:
 rows=[]
 for name in ['RA1_PiPER','RA2_FR5','RA3_PiPER']:
  o=item(r,name);q=o.Joints().list();assert len(q)==6
  rows.append({'name':name,'parent':o.Parent().Name(),'joints':q,'world':o.PoseAbs().rows,'tcp':o.PoseTool().rows,'reference':o.PoseFrame().rows})
 hosts=json.loads((ROOT/'data/Final_CAD_Poses.json').read_text(encoding='utf8'));screws=json.loads((ROOT/'data/External_Screw_Inventory.json').read_text(encoding='utf8'))
 assert len(hosts)==9 and len(screws)==26
 for x in hosts:item(r,x['name'])
 for x in screws:item(r,x['rdk_name'])
 conveyors=[o.Name() for o in r.ItemList(2) if o.Name().startswith('Conveyor_')]
 frames=r.ItemList(3,True)
 out={'status':'READ_ONLY_CHECK_PASS','runmode':r.RunMode(),'station':station(r).Name(),'project_root':str(ROOT),'robodk_version':r.Version(),'python':sys.version,'packages':{n:importlib.metadata.version(n) for n in ['robodk','numpy']},'robots':rows,'conveyors':conveyors,'frames':frames,'main_groups':len(hosts),'external_screws':len(screws),'required_files':required,'item_counts':{str(t):len(r.ItemList(t)) for t in [1,2,3,4,5,8,10]},'scope':'No motion, force, load, fit or all-path safety certification'}
 (ROOT/'data/Environment_Verification.json').write_text(json.dumps(out,ensure_ascii=False,indent=2),encoding='utf8')
 print(json.dumps(out,ensure_ascii=False,indent=2))
finally:r.Disconnect()
