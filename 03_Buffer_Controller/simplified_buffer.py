"""Direct whole-tray handoff, with two in-deck indexing fingers."""
import csv
import math
from pathlib import Path

from robodk.robolink import ITEM_TYPE_OBJECT, RUNMODE_SIMULATE
from robodk.robomath import Mat, invH, transl

from buffer_controller import attach_static, block, check, delta, frame, occurrence, rigid_group
from buffer_inventory import Inventory

ROOT=Path(__file__).resolve().parents[1]
CAD=ROOT/'01_CAD_Imported'
RELEASE=transl(2500,-170,780)
LEVELS=(300,540,780,1020,1260,1500)
TRAY_IDS=(21,31,41,51,61,71)
ANGLE=0
RECEIVE_U,RECEIVE_V=250,-225
DECK=32
POSE=transl(3455,-420,0)*Mat([[0,0,1,0],[1,0,0,0],[0,1,0,0],[0,0,0,1]])
CROSS_PITCH=250
CELLS=tuple((RECEIVE_U-i*CROSS_PITCH,RECEIVE_V+300) for i in (0,1,2))+tuple(
    (RECEIVE_U-i*CROSS_PITCH,RECEIVE_V) for i in (2,1,0))
PUSH_EDGE=97.5
PUSH_CORNER=0
PARK_U=RECEIVE_U+PUSH_EDGE+9
# The exposed receiving cell is physical slot 1. On an empty tray the
# furthest cells are filled first so the receiving cell stays accessible.
CELL_IDS=(4,5,6,3,2,1)
LOAD_Z=780-800-DECK
EXTRACT=730
PIN_STROKE=17
COMPATIBILITY_DATUM='Conveyor_Output_CarrierPlate_CONCEPT'
CONTROLLER_BLOCK='KDU_1A_Controller_FIXED_CONCEPT'


def remove_controller_block(link):
    item=link.Item(CONTROLLER_BLOCK,ITEM_TYPE_OBJECT)
    if item.Valid() and item.Name()==CONTROLLER_BLOCK:
        check(not item.Childs(),'The controller housing has dependent station objects')
        item.Delete()
        return True
    return False


def deploy(link, reuse_clamps=False):
    check(link.RunMode()==RUNMODE_SIMULATE,'Offline simulation is required')
    link.Command('CollisionMapMaxSize','1200')
    link.Render(False)
    remove_controller_block(link)
    station=link.ActiveStation()
    for name in ('Finished_Product_Buffer','Buffer_Cassette_Shuttle','Direct_Load_Guide'):
        item=link.Item(name)
        if item.Valid() and item.Name()==name:
            item.Delete()
    # The original release pose stays available as a geometry-free reference.
    out=link.Item('Conveyor_Output_Layout')
    if out.Valid() and out.Name()=='Conveyor_Output_Layout':
        out.Delete()
    marker=link.Item(COMPATIBILITY_DATUM)
    if not marker.Valid() or marker.Name()!=COMPATIBILITY_DATUM:
        frame(link,COMPATIBILITY_DATUM,station,RELEASE)
    root=frame(link,'Finished_Product_Buffer',station,POSE)
    rack=frame(link,'Buffer_Fixed_Rack',root)
    tower=frame(link,'Buffer_Lift_Tower',root)
    lift=frame(link,'Buffer_Z_Lift',root)
    extractor=frame(link,'Buffer_X_Extractor',lift)
    pin=frame(link,'Buffer_Engagement_Pin',extractor)
    stage=frame(link,'Buffer_Index_Stage',lift)
    gray=[.52,.58,.64,1]
    blue=[.12,.4,.72,1]
    yellow=[1,.74,.12,1]
    with (ROOT/'CAD_COMPONENT_MANIFEST.csv').open(encoding='utf-8-sig',newline='') as stream:
        source={int(row['id']):row for row in csv.DictReader(stream)}
    rigid_group(link,CAD/'rigid_groups/rack_and_docking.stl',rack,gray)
    # Install the same lift at the opposite side of its platform so its mast
    # and guides clear the original FR5 reach sweep. No extension is fitted.
    mirrored=CAD/'simplified/opposite_side'
    rigid_group(link,mirrored/'tower.stl',tower,gray)
    rigid_group(link,mirrored/'lift_carriage.stl',lift,blue)
    for ident,parent in [(i,rack) for i in (3,5,7,9)]+[(i,tower) for i in (83,84)]+[(98,lift),(105,extractor),(106,pin)]:
        color=yellow if ident==106 else (gray if ident<89 else blue)
        if ident in (83,84,98):
            part=link.AddFile(str(mirrored/f'{ident:03}.stl'),parent)
            check(part.Valid(),'Opposite-side lift mesh could not be loaded')
            part.setName(f"CAD_{ident}_{source[ident]['name']}")
            part.setPose(transl(0,0,0))
            part.setColor(color)
        else:
            occurrence(link,source[ident],parent,color)
    for number,height,ident in zip(range(1,7),LEVELS,TRAY_IDS):
        tray=frame(link,f'Buffer_Tray_{number:02}',rack,transl(0,height,0))
        mesh=link.AddFile(str(CAD/'simplified'/f'{ident:03}.stl'),tray)
        mesh.setName(f'Buffer_Tray_Geometry_{number:02}')
        mesh.setPose(transl(0,-height,0))
        mesh.setColor([.28,.42,.54,1])
        for slot,(u,v) in zip(CELL_IDS,CELLS):
            frame(link,f'Buffer_Tray_{number:02}_Slot_{slot:02}',tray,transl(u,DECK,v))
    depth=frame(link,'Buffer_Depth_Index_Finger',extractor,transl(0,801+DECK,RECEIVE_V-730-PUSH_EDGE))
    cross=frame(link,'Buffer_Cross_Index_Finger',stage,transl(PARK_U,820+DECK,RECEIVE_V-730+PUSH_CORNER))
    block(link,depth,'Buffer_Depth_Index_Contact',(-12,0,-4,12,7,0),blue)
    block(link,cross,'Buffer_Cross_Index_Contact',(0,0,-14,4,7,14),blue)
    # The crossed linear finger is confined to the platform. The orthogonal
    # push uses the existing extractor carriage while the tray is pinned to
    # the platform and its U-slot coupling is released.
    guide=RECEIVE_V-730+PUSH_CORNER
    block(link,stage,'Buffer_Internal_Cross_Guide',(-409,709,guide-15,409,716,guide+15),blue)
    old_pool=link.Item('Buffer_Test_Infeed')
    if not old_pool.Valid() or old_pool.Name()!='Buffer_Test_Infeed':
        frame(link,'Buffer_Test_Infeed',station)
    link.Render(True)
    link.Update()
    return TrayBuffer(link)


class TrayBuffer:
    def __init__(self,link,callback=None):
        self.link=link
        self.lift=self.item('Buffer_Z_Lift')
        self.rack=self.item('Buffer_Fixed_Rack')
        self.x_axis=self.item('Buffer_X_Extractor')
        self.pin=self.item('Buffer_Engagement_Pin')
        self.cross=self.item('Buffer_Cross_Index_Finger')
        self.depth=self.item('Buffer_Depth_Index_Finger')
        self.trays=[self.item(f'Buffer_Tray_{i:02}') for i in range(1,7)]
        self.level=None
        self.inventory=Inventory()
        self.waiting=False
        self.in_zone=False
        self.callback=callback
        self.log=[]

    def item(self,name):
        value=self.link.Item(name)
        check(value.Valid() and value.Name()==name,f'Missing {name}')
        return value

    def position(self,item,end,phase,follow=None):
        check(not self.in_zone,f'FR5 blocks {phase}')
        initial=item.Pose()
        start=initial.Pos()
        count=max(1,math.ceil(math.dist(start,end)/24))
        for i in range(1,count+1):
            t=i/count
            p=[a+(b-a)*t for a,b in zip(start,end)]
            transformed=Mat(initial.rows)
            transformed.setPos(p)
            item.setPose(transformed)
            if follow:
                follow(p)
            if self.callback:
                self.callback(self,phase,i,count)
        self.log.append({'phase':phase,'axis':item.Name(),'start_mm':start,'end_mm':end,'samples':count})
        check(math.dist(item.Pose().Pos(),end)<.001,f'{phase}: axis missed target')

    def z(self,y):
        check(abs(self.x_axis.Pose().Pos()[2])<.001,'Z requires retracted X')
        self.position(self.lift,(0,y,0),'Z')

    def x(self,value,phase,follow=None):
        self.position(self.x_axis,(0,0,value),phase,follow)

    def coupling(self,tray,engage):
        expected_y=-8 if engage else 9
        slot=tray.PoseAbs()*transl(0,0,-307.5)
        head=self.pin.PoseAbs()*transl(0,792,-1037.5)
        x,y,v=(invH(slot)*head).Pos()
        check(max(abs(x),abs(v),abs(y-expected_y))<.01,f'Pin alignment invalid: {x,y,v}')
        self.position(self.pin,(0,PIN_STROKE if engage else 0,0),'PIN_ENGAGE' if engage else 'PIN_RELEASE')

    def extract(self,level):
        self.z(LEVELS[level]-800)
        self.x(EXTRACT,'X_TO_TRAY')
        tray=self.trays[level]
        self.coupling(tray,True)
        attach_static(tray,self.x_axis)
        self.x(0,'X_EXTRACT')
        self.level=level
        self.z(LOAD_Z)
        self.coupling(tray,False)
        attach_static(tray,self.lift)

    def return_tray(self):
        check(self.level is not None and not self.waiting,'Cannot return a reserved or missing tray')
        tray=self.trays[self.level]
        self.coupling(tray,True)
        attach_static(tray,self.x_axis)
        self.z(LEVELS[self.level]-800)
        self.x(EXTRACT,'X_RETURN')
        target=self.rack.PoseAbs()*transl(0,LEVELS[self.level],0)
        check(delta(tray.PoseAbs(),target)<.001,'Tray did not dock in its original rack slot')
        attach_static(tray,self.rack)
        self.coupling(tray,False)
        self.x(0,'X_PARK')
        self.level=None
        self.z(0)

    def stage(self):
        if self.inventory.full:
            self.link.setParam('buffer_full','1')
            return False
        address=self.inventory.next_slot()
        check(not self.waiting and not self.in_zone,'Tray already reserved')
        if self.level is None:
            self.extract(address[0])
        check(address[0]==self.level,'Wrong tray staged')
        point=(self.current_tray().PoseAbs()*transl(RECEIVE_U,DECK,RECEIVE_V)).Pos()
        check(math.dist(point,RELEASE.Pos())<.001,'Actual tray deck missed the frozen FR5 point')
        self.waiting=True
        self.link.setParam('loading_position_ready','1')
        return True

    def current_tray(self):
        check(self.level is not None,'No extracted tray')
        return self.trays[self.level]

    def reserve_zone(self):
        check(self.waiting,'No tray available for FR5')
        self.in_zone=True

    def clear_zone(self):
        self.in_zone=False

    def verify_release_support(self,product):
        tray=self.current_tray()
        check(product.Parent().item==tray.item,'Finished part is not a child of the actual tray')
        check(delta(product.PoseAbs(),RELEASE)<=1,'Original world release pose departed from datum')
        return {'tray':tray.Name(),'parent':product.Parent().Name(),'world_mm':product.PoseAbs().Pos(),
                'deck_z_mm':(tray.PoseAbs()*transl(RECEIVE_U,DECK,RECEIVE_V)).Pos()[2]}

    def store(self,product):
        check(self.waiting and not self.in_zone,'Handoff is unfinished or FR5 is in the zone')
        self.verify_release_support(product)
        level,slot=self.inventory.next_slot()
        u,v=CELLS[slot]
        start=product.Pose()

        def follow(coordinates):
            pose=Mat(start.rows)
            pose.setPos(coordinates)
            product.setPose(pose)
            check(product.Parent().item==self.current_tray().item,'Indexed part left the tray')

        cross_v=RECEIVE_V-730+PUSH_CORNER
        if u!=RECEIVE_U:
            self.position(self.cross,(RECEIVE_U+PUSH_EDGE,820+DECK,cross_v),'CROSS_ALIGN')
            self.position(self.cross,(RECEIVE_U+PUSH_EDGE,801+DECK,cross_v),'CROSS_CONTACT')
            self.position(self.cross,(u+PUSH_EDGE,801+DECK,cross_v),'CROSS_INDEX',
                          lambda position: follow((position[0]-PUSH_EDGE,DECK,RECEIVE_V)))
            self.position(self.cross,(u+PUSH_EDGE,820+DECK,cross_v),'CROSS_LIFT_FREE')
            self.position(self.cross,(PARK_U,820+DECK,cross_v),'CROSS_RETRACT')
        if v!=RECEIVE_V:
            self.position(self.depth,(u+PUSH_CORNER,801+DECK,RECEIVE_V-730-PUSH_EDGE),'DEPTH_ALIGN')
            self.x(v-RECEIVE_V,'X_INDEX', lambda position: follow((u,DECK,RECEIVE_V+position[2])))
            self.x(0,'X_INDEX_RETRACT')
        self.inventory.put((level,slot),product)
        self.waiting=False
        self.link.setParam('loading_position_ready','0')
        self.log.append({'phase':'STORED','level':level+1,'slot':CELL_IDS[slot],'product':product.Name(),
                         'parent':product.Parent().Name(),'tray_mm':product.Pose().Pos()})
        if slot==5:
            self.return_tray()
        if self.inventory.full:
            self.link.setParam('buffer_full','1')

    def verify_storage(self):
        records=[]
        for level,row in enumerate(self.inventory.rows):
            for slot,product in enumerate(row):
                if product is None:
                    continue
                u,v=CELLS[slot]
                check(product.Parent().item==self.trays[level].item and
                      math.dist(product.Pose().Pos(),(u,DECK,v))<.001,
                      'Stored part changed its tray or its slot')
                records.append({'id':product.Name(),'tray':level+1,'slot':CELL_IDS[slot],
                                'parent':product.Parent().Name(),'world_mm':product.PoseAbs().Pos()})
        return records
