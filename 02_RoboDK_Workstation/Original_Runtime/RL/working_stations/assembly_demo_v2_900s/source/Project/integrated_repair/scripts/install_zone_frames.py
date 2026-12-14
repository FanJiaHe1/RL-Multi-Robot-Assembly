from repair_common import *
r=connect();r.Render(False);cfg=json.loads((ROOT/'config/safety_zones.yaml').read_text(encoding='utf8'))
for z in cfg['zones']:
 name='SafetyZone_'+z['name'];old=r.Item(name,ITEM_TYPE_FRAME)
 frame=old if old.Valid() else r.AddFrame(name,station(r));frame.setPose(transl(*z['center_mm']));frame.setVisible(False)
 geom=r.Item(name+'_Bounds',ITEM_TYPE_OBJECT)
 if not geom.Valid():geom=box(r,name+'_Bounds',z['size_mm'],eye(4),frame,(.2,.7,.95,.08))
 geom.setVisible(False)
 z['station_frame']=name;z['geometry_status']='Installed as independently showable display-only boundary; excluded from physical Collision Map'
cfg['method']='Conservative whole-robot bounds plus all descendant tool/mechanism/carried-object bounds, 20mm margin; not TCP-only'
cfg['controlled_shared_zones']=['Central_Assembly_Zone','Conveyor_Transfer_Zone']
cfg['reservation_policy']='One owner for all robot operations; other robots must remain at verified home and clear of controlled shared bounds'
cfg['RA3_fastening_zone_note']='Motion-region visualization includes fixed robot mounting area; exclusive shared-space release uses the controlled shared zones and verified home condition'
(ROOT/'config/safety_zones.yaml').write_text(json.dumps(cfg,ensure_ascii=False,indent=2),encoding='utf8')
r.Save(str(ROOT/'Group14_3Robot_Repaired.rdk'),station(r));print('ZONE_FRAMES_INSTALLED',len(cfg['zones']),flush=True);r.Disconnect()
