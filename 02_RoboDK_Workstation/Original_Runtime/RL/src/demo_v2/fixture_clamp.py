"""Explicit local clamp animation, not an RA3 path or a hardware claim.

The fourth existing NEZI socket is obstructed for the full robot-held driver.
The user-authorized demonstration represents it as an internal fixture actuator.
Only its 2.5mm AF working tip is drawn; drive, housing and stiffness are omitted.
"""
from .concept_tool import cylinder
from .common import *
from .trajectory import duration,interp_pose
from .parameters import MODEL
import math,time

FRAME='Demo_Fixture_H2P5_Tip_Frame'
BIT='Demo_Fixture_H2P5_Working_Tip'
GROUP='Legacy6_M6_Worm_Motor_Mount_Coupling'

def create(r,target):
    old=r.Item(FRAME)
    if old.Valid():old.Delete()
    parent=r.Item('Central_Fixture_Product_Datum');frame=r.AddFrame(FRAME,parent)
    frame.setPoseAbs(target*transl(0,0,-1));frame.setVisible(False)
    bit=r.AddShape(Mat(np.asarray(cylinder([0,0,-2],[0,0,0],2.5/math.sqrt(3),6)).T.tolist()))
    bit.setName(BIT);bit.setParent(frame);bit.setPose(eye(4));bit.setColor([.95,.65,.15,1])
    states=[];aa=[];bb=[];ii=[];jj=[]
    for obj in r.ItemList():
        if obj.Type() not in [2,4,5] or obj.item==bit.item:continue
        count=(6 if obj.Name()=='RA1_RobotiQ_2F85_Mechanism' else len(obj.Joints().list())) if obj.Type()==2 else 0
        for link in range(count+1):
            display=obj.Name().startswith(('Envelope_VisualRotationMarker_','Boundary_Display','SafetyZone_')) or obj.Name()=='Legacy6_Worm_Combined_REFERENCE_ONLY'
            states.append(int(not display and obj.Name()!=GROUP));aa.append(bit);bb.append(obj);ii.append(0);jj.append(link)
    r.setCollisionActivePairList(states,aa,bb,ii,jj);r.Update()
    return frame

def definition(target):
    axial=duration(1,MODEL['approach_reference_speed_mm_s']*MODEL['speed_override'],MODEL['linear_acceleration_mm_s2'])
    spin=1.875*MODEL['illustrative_turns']/(MODEL['spindle_reference_rpm']*MODEL['speed_override']/60)
    phases=[{'name':'fixture_tip_engage','seconds':axial,'from_offset':-1,'to_offset':0,'turns':0},
            {'name':'ILLUSTRATIVE_EXISTING_CLAMP','seconds':spin+MODEL['clamp_settle_s'],'from_offset':0,'to_offset':0,'turns':MODEL['illustrative_turns']},
            {'name':'fixture_tip_retract','seconds':axial,'from_offset':0,'to_offset':-1,'turns':0}]
    depth=MODEL['fixture_tip_clearance_retract_mm'];park=MODEL['fixture_tip_park_y_distance_mm'];speed=MODEL['approach_reference_speed_mm_s']*MODEL['speed_override']
    phases += [{'name':'fixture_tip_clearance_withdraw','seconds':duration(depth-1,speed,MODEL['linear_acceleration_mm_s2']),'from_offset':-1,'to_offset':-depth,'turns':0,'allow_socket_contact':False},
               {'name':'fixture_tip_park_outside_product','seconds':duration(park,speed,MODEL['linear_acceleration_mm_s2']),'from_offset':-depth,'to_offset':-depth,'turns':0,'world_y_shift_to':park,'allow_socket_contact':False}]
    return {'kind':'fixture_clamp','target':target.rows,'duration_s':sum(x['seconds'] for x in phases),
        'label':'M6 第2处 H2.5 夹具驱动头局部动画','phases':phases,'bit_AF_mm':2.5,'visual_tip_length_mm':2,
        'backend':'FIXTURE_TIP_ONLY_SIMULATION','RA3_path_status':'NOT_VERIFIED_OBSTRUCTED',
        'assumption':'User-authorized simplified internal process: only working-tip animation; actuator body, drive and manufacturing feasibility omitted; RA3 remains at safe wait; NOT physical fastening validation',
        'external_inventory_consumption':0}

def execute(r,op,rate=None,checker=None):
    target=Mat(op['target']);frame=create(r,target);records=[]
    for phase in op['phases']:
        r.setCollisionActivePair(0 if phase.get('allow_socket_contact',True) else 1,r.Item(BIT),r.Item(GROUP))
        started=time.perf_counter();distance=abs(phase['to_offset']-phase['from_offset'])+abs(phase.get('world_y_shift_to',0))
        count=max(11,math.ceil(phase['turns']*360/10)+1,math.ceil(distance/.5)+1)
        if rate:count=max(count,math.ceil(phase['seconds']/rate*25)+1)
        wall=max(phase['seconds']/rate,(count-1)/25) if rate else 0
        for u in np.linspace(0,1,count):
            blend=10*u**3-15*u**4+6*u**5
            offset=phase['from_offset']+(phase['to_offset']-phase['from_offset'])*blend
            frame.setPoseAbs(transl(0,phase.get('world_y_shift_to',0)*blend,0)*target*transl(0,0,offset)*rotz(2*math.pi*phase['turns']*blend))
            if checker:checker()
            if rate:
                delay=started+u*wall-time.perf_counter()
                if delay>0:time.sleep(min(delay,.1))
        records.append({'phase':phase['name'],'samples':count,'model_seconds':phase['seconds'],'final_tip_pose':frame.PoseAbs().rows})
    r.Update();return records
