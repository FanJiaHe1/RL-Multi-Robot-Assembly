"""RoboDK test of 36 continuous in-tray indexes using pre-existing objects."""
import argparse
from itertools import combinations
import json
import math
import os
from pathlib import Path

from robodk.robolink import Robolink
from robodk.robomath import invH, point_Zaxis_2_pose, transl
from buffer_controller import attach_static, check
from buffer_inventory import Inventory
from simplified_buffer import CAD, RELEASE, ROOT, TrayBuffer, deploy


def run():
    parser=argparse.ArgumentParser()
    parser.add_argument('--port',type=int,default=20628)
    parser.add_argument('--count',type=int,choices=(1,6,36),default=36)
    parser.add_argument('--with-controller',action='store_true')
    args=parser.parse_args()
    exe=os.environ['IAR_ROBODK_EXE']
    r=Robolink(port=args.port,robodk_path=exe,args=['-NEWINSTANCE'])
    if args.with_controller:
        station=r.AddFile(str(ROOT/'RoboDK/Group14_IAR_Final.rdk'))
        controller=r.Item('KDU_1A_Controller_FIXED_CONCEPT')
        check(controller.Valid(),'Original KDU controller could not be found')
        controller_box=controller.setParam('BoundingBox')
        buf=TrayBuffer(r)
    else:
        station=r.AddStation('Group14_Simplified_Buffer_Capacity')
        buf=deploy(r)
    pool=buf.item('Buffer_Test_Infeed')
    r.Render(False)
    template=r.AddFile(str(CAD/'test_product/Test_Product_Envelope.stl'),pool)
    check(template.Valid(),'Source product mesh failed')
    template.setColor([.62,.72,.79,1])
    template.Copy()
    copies=r.Paste(pool,args.count-1) if args.count>1 else []
    objects=[template,*([copies] if args.count==2 else copies)]
    origins={}
    for index,obj in enumerate(objects):
        obj.setName(f'Simplified_Test_Product_{index+1:03}')
        at=transl(7700+index%9*310,-600+index//9*345,500)
        origins[obj.item]=at
        obj.setPose(at)
    r.Render(True)
    collisions=[]
    checked=0
    controller_pairs=0
    active=None

    def observe(controller,phase,index,total):
        nonlocal checked,controller_pairs
        if args.with_controller and controller.level is not None and (index%2==0 or index in (1,total)):
            if phase in ('CROSS_INDEX','X_INDEX','X_EXTRACT','X_RETURN','Z'):
                r.Update()
                products=[item for item in controller.inventory.rows[controller.level] if item is not None]
                if active is not None:
                    products.append(active)
                for item in products:
                    box=item.setParam('BoundingBox')
                    if all(u<=y and x<=v for x,y,u,v in zip(box['min'],box['max'],controller_box['min'],controller_box['max'])):
                        controller_pairs+=1
                        check(not r.Collision(item,fixture),'The loaded product hits the original screw controller')
        if phase in ('CROSS_INDEX','X_INDEX') and active is not None:
            r.Update()
            tray=controller.current_tray()
            support=tray.Childs()[0].setParam('BoundingBox')['max'][2]
            bottom=active.setParam('BoundingBox')['min'][2]
            check(abs(support-bottom)<.011,f'Lost the tray support during {phase}')
            for other in controller.inventory.rows[controller.level]:
                if other is None:
                    continue
                checked+=1
                if r.Collision(active,other):
                    collisions.append([active.Name(),other.Name(),phase,index])
                    raise RuntimeError(f'Index struck a stored product: {collisions[-1]}')

    if args.with_controller:
        fixture=controller
    (ROOT/'05_Test_Results').mkdir(exist_ok=True)
    buf.callback=observe
    report={'products_requested':args.count,'results':{},'index_collisions':collisions}
    suffix='_With_Controller' if args.with_controller else ''
    path=ROOT/'05_Test_Results'/f'Simplified_Capacity_{args.count:02}{suffix}.json'
    deck_snap=[3280,-430,985]
    eye=[4700,-3450,2600]
    r.setViewPose(invH(point_Zaxis_2_pose(eye,[x-y for x,y in zip(eye,deck_snap)],[0,0,1])))
    r.Update()
    try:
        for index,obj in enumerate(objects):
            check(buf.stage(),'Buffer rejected a valid capacity request')
            # Load the pre-generated model at the frozen fixture datum for
            # this isolated test. All transport after handoff is incremental.
            obj.setPoseAbs(RELEASE)
            attach_static(obj,buf.current_tray())
            active=obj
            buf.store(obj)
            active=None
            buf.verify_storage()
            print('Indexed',index+1,'/',args.count,flush=True)
        if buf.level is not None:
            buf.return_tray()
        records=buf.verify_storage()
        report['stored']=records
        check(len({row['id'] for row in records})==args.count,'Duplicate or missing stored product')
        report['results']['continuous_supported_index_and_tray_parent']='PASS'
        if args.count==36:
            check(buf.inventory.full and not buf.stage(),'Request 37 was not rejected')
            all_pairs=list(combinations(objects,2))
            report['final_collision_pairs_checked']=len(all_pairs)
            report['final_collision_pairs']=[(a.Name(),b.Name()) for a,b in all_pairs if r.Collision(a,b)]
            check(not report['final_collision_pairs'],'Final product meshes overlap')
            report['results'].update(capacity_36='PASS',reject_37='PASS',stored_object_clearance='PASS')
            r.Update()
            if not args.with_controller:
                r.Command('Snapshot',str(ROOT/'05_Test_Results/Buffer_Full.png'))
                r.Save(str(ROOT/'05_Test_Results/Buffer_Full.rdk'),station)
        for product in objects:
            attach_static(product,pool)
            product.setPose(origins[product.item])
        buf.inventory=Inventory()
        check(all(o.Parent().item==pool.item for o in objects),'Reset failed to preserve object identity')
        report['results']['clear_and_restore_same_objects']='PASS'
    finally:
        report['index_selected_product_pairs_checked']=checked
        if args.with_controller:
            report['product_controller_narrow_phase_pairs']=controller_pairs
        report['motion']=buf.log
        path.write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf8')


if __name__=='__main__':
    run()
