from repair_common import *
r=connect();r.Render(False);r.TIMEOUT=180;r.COM.settimeout(180);update(r);out=[]
for n in ['Conveyor_A_Infeed_Spare_CarrierPlate_ON_FLOOR','Conveyor_B_Infeed_Spare_CarrierPlate_ON_FLOOR']:
 o=item(r,n);before=o.setParam('BoundingBox');p=o.PoseAbs();p.setPos((np.array(p.Pos())+[0,0,-before['min'][2]]).tolist());o.setPoseAbs(p);update(r);after=o.setParam('BoundingBox');assert abs(after['min'][2])<.001,after
 out.append({'name':n,'before':before,'after':after,'reason':'Correct center-origin carrier geometry: bottom, not center, rests at Z0'})
dump('Spare_Plate_Support_Repair.json',out);r.Save(str(ROOT/'Group14_3Robot_Repaired.rdk'),station(r));print('SPARE_PLATES_SEATED',flush=True);r.Disconnect()
