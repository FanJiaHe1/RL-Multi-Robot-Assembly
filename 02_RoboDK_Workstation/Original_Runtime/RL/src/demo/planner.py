"""Compile scene-specific demonstration tracks. No physical assembly claims."""
from .trajectory import *
from .parameters import parameter_hash
from src.assembly.first_feed import copied_helpers
import contextlib, time, traceback
from .concept_tool import ConceptExchange,angled_tool,BIT_NAME,BODY_NAME,EXTENSION,driver_extension,driver_adapter
from .positioner import Positioner,tilted_fixture,POST

ROBOT_NAMES={'RA1':'RA1_PiPER','RA2':'RA2_FR5','RA3':'RA3_PiPER'}
TOOLS={'RA1':'RA1_Gripping_TCP_CANDIDATE','RA2':'RA2_ActualCAD_Gripping_TCP_CANDIDATE','RA3':'Screwdriver_TCP'}

def apply_demo_layout(r):
    r.setParam('Demo_H3_Extension_mm','0')
    records=[]
    for name in ['RA1_PiPER_Base','RA1_PiPER_Pedestal_CONCEPT']:
        item=r.Item(name);old=item.PoseAbs();item.setPoseAbs(transl(60,0,0)*old)
        records.append({'item':name,'before':old.rows,'after':item.PoseAbs().rows,'reason':'Demo-only local relocation +60mm X makes M1 CAD seating reachable with unchanged TCP and joint limits; reduced from rejected 160mm candidate'})
    save(DEMO/'data/layout_changes.json',records)
    save(DEMO/'data/layout_spec.json',{'RA1_base_and_pedestal_dx_mm':60,'geometry_source':'Rev2 immutable 32-screw scene','TCP_and_limits':'UNCHANGED','display_markers':'NONPHYSICAL_COLLISION_EXCLUDED'})
    r.Update()
    all_items=r.ItemList();markers=[x for x in all_items if x.Name().startswith('Envelope_VisualRotationMarker_')]
    states=[];aa=[];bb=[];ii=[];jj=[]
    for marker in markers:
        for other in all_items:
            if other.Type() not in [2,4,5] or marker.item==other.item:continue
            count=(6 if other.Name()=='RA1_RobotiQ_2F85_Mechanism' else len(other.Joints().list())) if other.Type()==2 else 0
            for link in range(count+1):states.append(0);aa.append(marker);bb.append(other);ii.append(0);jj.append(link)
    if states:r.setCollisionActivePairList(states,aa,bb,ii,jj)
    save(DEMO/'data/display_exclusions.json',{'objects':[x.Name() for x in markers],'reason':'Nonphysical visual rotation markers, already excluded from legacy physical_items; no physical geometry excluded','pairs':len(states)})

class Planner:
    def __init__(self,b,c,v,scope):
        self.b,self.r,self.c,self.v,self.Scope=b,b.link,c,v,scope.ScopedCollisionMap
        self.r.Render(False)
        apply_demo_layout(self.r)
        self.items={x.Name():x for x in self.r.ItemList()}
        self.robots={k:self.items[n] for k,n in ROBOT_NAMES.items()}
        for k,rb in self.robots.items():rb.setPoseTool(self.items[TOOLS[k]]);rb.setPoseFrame(rb.Parent())
        self.nr={k:NumericalRobot(rb) for k,rb in self.robots.items()}
        self.homes={k:rb.Joints().list() for k,rb in self.robots.items()}
        self.final={x['name']:x for x in c.read('Final_CAD_Poses.json')}
        self.screws=c.read('External_Screw_Inventory.json')
        self.process=c.read('Rev2_Assembly_Process_Map.json')['operations']
        self.tracks=c.read('Screw_Infeed_Configuration.json')['tracks']
        self.fixture=self.items['Central_Fixture_Product_Datum']
        self.spindle=self.items['Screwdriver_Axis'];self.spindle_origin=self.spindle.Pose();self.exchange=ConceptExchange(self.r);self.positioner=Positioner(self.r)
        self.ops=[];self.actions={};self.checks=[];self.contacts=[];self.permanent=[];self.extra=[]
        self.installed=[];self.screw_done=[];self.held=None;self.task='';self.label='';self.mode='H3';self.counter=0
        self.r.setParam('ASSEMBLY_DEMO','1');self.r.setParam('PHYSICAL_VALIDATION_STATUS','NOT_VALIDATED')
    def world_final(self,name):return self.fixture.PoseAbs()*Mat(self.final[name]['pose'])
    def add_contact(self,a,b,phase,reason,permanent=False,ia=0,ib=0):
        pair=(a,b,ia,ib)
        target=self.permanent if permanent else self.extra
        if pair not in target:target.append(pair)
        row={'objects':[a,b],'links':[ia,ib],'task':self.task,'phase':phase,'reason':reason,'physical_validation':'NOT_VALIDATED'}
        if row not in self.contacts:self.contacts.append(row)
    def assembly_contacts(self,name,phase):
        # The CAD defines intended rigid mates; only pairs that actually touch in
        # the final CAD pose are admitted, only during final seating/installed.
        obj=self.items[name];old=obj.PoseAbs();obj.setPoseAbs(self.world_final(name));self.r.Update()
        for other in self.installed:
            if self.r.Collision(obj,self.items[other]):self.add_contact(name,other,phase,'Final CAD rigid mating interface',True)
        if name=='Base Plat':self.add_contact(name,'Fixture_Carrier_CONCEPT',phase,'Base support on fixture',True)
        if name=='Worm Gear':
            self.add_contact(name,'Legacy6_M6_Worm_Motor_Mount_Coupling',phase,'Rev2 final CAD mating faces coincide at world Y=42.5mm in the nominal fixture pose; declared seating contact, not a blanket collision-depth tolerance',True)
        obj.setPoseAbs(old)
    def full_check(self):
        self.v.apply_map(self.r)
        for a,b,i,j in self.permanent+self.extra:self.r.setCollisionActivePair(0,self.items[a],self.items[b],i,j)
        self.r.Update();pairs=[[a.Name(),b.Name(),i,j] for a,b,i,j in self.r.CollisionPairs()] if self.r.Collisions() else []
        if pairs:raise RuntimeError('STATIC_COLLISION '+str(pairs))
    def check_path(self,axis,qs,label,rotation=False):
        self.counter+=1;rb=self.items[axis];original=rb.Joints().list();hit=None;max_step=0
        free=[self.spindle.Name()] if rotation else []
        with self.Scope(self.r,[axis],f'Demo_{self.counter}',exceptions=self.permanent+self.extra,movable_objects=free):
            for k,q in enumerate(qs):
                rb.setJoints(q)
                if rotation:self.spindle.setPose(self.spindle_origin*rotz(2*math.pi*MODEL['illustrative_turns']*k/(len(qs)-1)))
                self.r.Update()
                if self.r.Collisions():
                    pairs=self.r.CollisionPairs()
                    hit={'sample':k,'q':q,'pairs':[[a.Name(),b.Name(),i,j] for a,b,i,j in pairs],
                         'bounds':{x.Name():x.setParam('BoundingBox') for pair in pairs for x in pair[:2]}}
                    break
            if hit:rb.setJoints(original)
        self.spindle.setPose(self.spindle_origin)
        row={'task':self.task,'label':label,'axis':axis,'samples':len(qs),'max_joint_step_deg':float(np.max(abs(np.diff(qs,axis=0)))) if len(qs)>1 else 0,'status':'COLLISION' if hit else 'SAMPLED_CLEAR','collision':hit}
        self.checks.append(row);save(DEMO/'data/path_checks.json',self.checks)
        if hit:raise RuntimeError('PATH_COLLISION '+json.dumps(row,ensure_ascii=False))
    def motion(self,robot,target,label,linear=False,rotation=False):
        rb=self.robots[robot];q0=rb.Joints().list();nr=self.nr[robot];start=nr.fk(q0)
        if linear:
            qs,stats=nr.linear(q0,target,step_mm=.5 if rotation or 'socket' in label.lower() else 3)
        else:
            q1=list(target) if isinstance(target,(list,np.ndarray)) else nr.solve(target,q0,True)
            qs=joint_samples(q0,q1);stats={}
        self.check_path(rb.Name(),qs,label,rotation)
        finish=nr.fk(qs[-1]);distance=pose_error(start,finish)[0]
        sec=timed_path(qs,distance if linear else 0,approach=linear)
        if rotation:sec=max(sec,1.875*MODEL['illustrative_turns']/(MODEL['spindle_reference_rpm']*MODEL['speed_override']/60))
        self.ops.append({'kind':'motion','robot':robot,'axis':rb.Name(),'label':label,'qs':qs,'duration_s':sec,'target':finish.rows,'backend':'NUMERICAL_IK_JOINT_PLAYBACK' if robot!='RA2' else 'NATIVE_JOINT_TARGET_PLAYBACK','spindle_turns':MODEL['illustrative_turns'] if rotation else 0,**stats})
        return finish
    def axis(self,name,value,label):
        rb=self.items[name];q0=rb.Joints().list();qs=joint_samples(q0,[value],5)
        self.check_path(name,qs,label)
        sec=duration(value-q0[0],MODEL['conveyor_speed_mm_s'],MODEL['linear_acceleration_mm_s2'])
        self.ops.append({'kind':'axis','axis':name,'qs':qs,'duration_s':sec,'label':label})
    def wait(self,label,sec):self.ops.append({'kind':'dwell','label':label,'duration_s':sec})
    def home(self,robot):
        q0=self.robots[robot].Joints().list();keep=len(self.ops)
        try:return self.motion(robot,self.homes[robot],'返回安全等待')
        except RuntimeError as first:
            last=first
            for lift in [200,350,100]:
                self.robots[robot].setJoints(q0);self.ops=self.ops[:keep]
                try:
                    self.motion(robot,transl(0,0,lift)*self.nr[robot].fk(q0),'回程抬升避让',True)
                    return self.motion(robot,self.homes[robot],'经高位返回安全等待')
                except Exception as ex:last=ex
            raise last
    def tool(self,hex_mm):
        mode='H'+str(hex_mm)
        extension=30 if (hex_mm==3 and self.task in ['M4_FASTEN','M5_FASTEN']) or (hex_mm==4 and self.task=='M6_FASTEN') else 0
        adapter=read(DEMO/'data/M6_adapter_candidate.json')['adapter'] if hex_mm==4 and self.task=='M6_FASTEN' else None
        driver_adapter(self.r,adapter)
        driver_extension(self.r,extension,hex_mm);self.items={x.Name():x for x in self.r.ItemList()};self.nr['RA3']=NumericalRobot(self.robots['RA3'])
        if self.mode=='H2.5' and hex_mm!=2.5:self.items['H3_Central_Shaft_CONCEPT'].Scale([3/2.5,3/2.5,1])
        if self.mode!='H2.5' and hex_mm==2.5:self.items['H3_Central_Shaft_CONCEPT'].Scale([2.5/3,2.5/3,1])
        h4=10 if hex_mm in [4,5] else 0;h5=20 if hex_mm==5 else 0
        for name,value in [('H5_Telescopic_Sleeve_CONCEPT',0),('H4_Telescopic_Sleeve_CONCEPT',h4),('H5_Telescopic_Sleeve_CONCEPT',h5)]:self.items[name].setJoints([value])
        self.ops.append({'kind':'tool','mode':mode,'h4':h4,'h5':h5,'duration_s':MODEL['concept_tool_exchange_s'] if hex_mm==2.5 else MODEL['tool_selection_s'],'label':'概念外部更换H2.5批头' if hex_mm==2.5 else '选择批头 '+mode,'geometry_scale_xy':2.5/3 if hex_mm==2.5 else 1,'extension_mm':extension,'mount_adapter':adapter});self.mode=mode
    def attach(self,name,robot):
        obj=self.items[name];W=obj.PoseAbs();T=self.nr[robot].fk(self.robots[robot].Joints().list());held=invH(T)*W
        parent=self.spindle if robot=='RA3' else self.items[TOOLS[robot]]
        obj.setParentStatic(parent)
        if max(pose_error(W,obj.PoseAbs()))>.01:raise RuntimeError('Attachment world pose jump')
        self.held=name
        self.ops.append({'kind':'attach','item':name,'robot':robot,'parent':parent.Name(),'held':held.rows,'expected_world':W.rows,'duration_s':MODEL['acquisition_s'],'label':'吸附/夹持 '+name,'physical_mechanism':'SIMULATION_ATTACHMENT_ONLY'})
        return held
    def release(self,name,final,parent):
        obj=self.items[name];err=pose_error(obj.PoseAbs(),final)
        if err[0]>1 or err[1]>1:raise RuntimeError('Release pose beyond 1mm/1deg '+str(err))
        obj.setParentStatic(self.items[parent]);obj.setPoseAbs(final);self.held=None
        self.ops.append({'kind':'release','item':name,'parent':parent,'final':final.rows,'alignment_error_mm':err[0],'alignment_error_deg':err[1],'duration_s':MODEL['release_s'],'label':'释放 '+name})
    def gripping_contacts(self,name,robot):
        if robot=='RA2':
            for i in range(1,5):self.add_contact(name,'RA2_Gripper_CAD_Slide_'+str(i),'grip/carry','Current workpiece and gripper contact',ib=1)
        else:
            for i in range(1,7):self.add_contact(name,'RA1_RobotiQ_2F85_Mechanism','grip/carry','Current workpiece and gripper contact',ib=i)
    def placement(self,proc):
        name=proc['station_item_name'];robot='RA1' if proc['owner']=='RA1_PiPER' else 'RA2'
        self.task=proc['process'];self.ops=[];self.extra=[];part=self.items[name]
        conveyor=proc['conveyor'];belt=self.items[conveyor]
        bb=part.setParam('BoundingBox');center=(np.array(bb['min'])+bb['max'])/2
        pick_x=1700 if robot=='RA1' else 2500
        index=belt.Joints().list()[0]+(pick_x-center[0])*(1 if robot=='RA1' else -1)
        self.axis(conveyor,float(index),'后续零件上料')
        bb=part.setParam('BoundingBox');center=(np.array(bb['min'])+bb['max'])/2
        self.gripping_contacts(name,robot)
        # Candidate jaws face the part sides; preserve the part's CAD transform.
        error=None
        startq=self.robots[robot].Joints().list()
        for yaw in [0,math.pi/2,math.pi,-math.pi/2]:
            grip_z=bb['max'][2]+5 if self.task=='M7' else bb['min'][2]+min(12,(bb['max'][2]-bb['min'][2])*.5)
            pick=transl(float(center[0]),float(center[1]),float(grip_z))*rotz(yaw)*rotx(math.pi)
            above=transl(0,0,100)*pick
            try:
                candidate_held=invH(pick)*part.PoseAbs()
                candidate_place=self.world_final(name)*invH(candidate_held)
                self.nr[robot].solve(candidate_place,startq,True)
                self.nr[robot].solve(transl(0,0,100)*candidate_place,startq,True)
                self.motion(robot,above,'抓取接近');self.motion(robot,pick,'抓取轴向接近',True);error=None;break
            except Exception as ex:
                error=ex;self.robots[robot].setJoints(startq)
                self.ops=[op for op in self.ops if op['kind']=='axis']
        if error:raise error
        held=self.attach(name,robot)
        self.add_contact(name,conveyor,'lift','Departing belt support')
        self.motion(robot,above,'抬起工件',True)
        self.extra=[x for x in self.extra if conveyor not in x[:2]]
        final=self.world_final(name);place=final*invH(held);approach=transl(0,0,100)*place
        before_transfer=self.robots[robot].Joints().list();keep=len(self.ops)
        try:self.motion(robot,approach,'转移至装配位')
        except RuntimeError as ex:
            if 'PATH_COLLISION' not in str(ex):raise
            last_error=ex
            for lift in [250,400,150]:
                self.robots[robot].setJoints(before_transfer);self.ops=self.ops[:keep]
                try:
                    elevated=transl(0,0,lift)*self.nr[robot].fk(before_transfer)
                    self.motion(robot,elevated,'安全通道抬升',True)
                    self.motion(robot,transl(0,0,lift)*approach,'高位转移至装配位')
                    self.motion(robot,approach,'从高位下降至接近点',True)
                    last_error=None;break
                except Exception as error:last_error=error
            if last_error:raise last_error
        self.assembly_contacts(name,'final_seating/installed')
        self.motion(robot,place,'装配轴向就位',True)
        self.release(name,final,self.fixture.Name());self.installed.append(name)
        self.motion(robot,approach,'装配退刀',True)
        self.extra=[];self.home(robot)
        self.actions[self.task]={'ops':self.ops,'duration_s':sum(x['duration_s'] for x in self.ops),'status':'PATH_PRECOMPUTED','placement':name}
        print('PLANNED',self.task,self.actions[self.task]['duration_s'],flush=True);self.persist()
    def screw_one(self,row):
        name=row['rdk_name'];obj=self.items[name];track=next(t for t in self.tracks if name in t['screws']);hex_mm=int(row['hex_bit_mm'])
        self.extra=[]
        targetq=track['first_index_mm']+track['pitch_mm']*track['screws'].index(name)
        self.axis(track['axis'],targetq,'螺钉送料 '+name);self.tool(hex_mm)
        C=Mat([[0,0,1,0],[1,0,0,0],[0,1,0,0],[0,0,0,1]])
        pick=obj.PoseAbs()*transl(1.8,0,0)*C*rotz(math.radians(getattr(self,'screw_roll_deg',30)))
        above=pick*transl(0,0,-60)
        self.motion('RA3',above,'PICK_APPROACH '+name)
        for tool,link in [('H3_Central_Shaft_CONCEPT',0),('H4_Telescopic_Sleeve_CONCEPT',1),('H5_Telescopic_Sleeve_CONCEPT',1)]:
            self.add_contact(name,tool,'socket/acquire/carry','Current screw drive engagement; fine thread details simplified',ib=link)
        if EXTENSION in self.items:self.add_contact(name,EXTENSION,'socket/acquire/carry','Current screw drive engagement with 30mm concept H4 extension')
        self.motion('RA3',pick,'PICK_SOCKET '+name,True)
        held=self.attach(name,'RA3')
        self.add_contact(name,track['axis'],'lift','Departing screw rail support')
        self.motion('RA3',above,'PICK_LIFT '+name,True)
        self.extra=[x for x in self.extra if track['axis'] not in x[:2]]
        final=self.world_final(row['group'])*Mat(row['native_transform'])
        start=final*transl(-MODEL['illustrative_feed_mm'],0,0);end_tcp=final*invH(held);start_tcp=start*invH(held);app=start_tcp*transl(0,0,-getattr(self,'hole_approach_mm',60))
        q0=self.robots['RA3'].Joints().list();keep=len(self.ops)
        try:self.motion('RA3',app,'HOLE_APPROACH '+name)
        except RuntimeError as first:
            last=first
            candidates=[(2050,app[1,3]),(2100,app[1,3]),(2050,app[1,3]-30)] if self.task=='M6_FASTEN' else [(1800,-160),(1770,-180),(1850,-180),(1800,-250)]
            for x,y in candidates:
                self.robots['RA3'].setJoints(q0);self.ops=self.ops[:keep]
                try:
                    side=Mat([row[:] for row in app.rows]);side[0,3]=x;side[1,3]=y
                    front=Mat([row[:] for row in app.rows]);front[1,3]=y
                    self.motion('RA3',side,'外侧安全转移 '+name)
                    self.motion('RA3',front,'沿工装前侧平移 '+name,True)
                    self.motion('RA3',app,'从前侧进入孔接近点 '+name,True)
                    last=None;break
                except RuntimeError as ex:last=ex
            if last:raise last
        transfer_ops=list(self.ops[keep:])
        old=obj.PoseAbs();obj.setPoseAbs(final);self.r.Update()
        for other in self.installed:
            if self.r.Collision(obj,self.items[other]):self.add_contact(name,other,'insertion/installed','Assigned final CAD screw-to-assembly contact',True)
        obj.setPoseAbs(old)
        self.motion('RA3',start_tcp,'INSERT_START '+name,True)
        self.motion('RA3',end_tcp,'ILLUSTRATIVE_FASTENING '+name,True,True)
        self.release(name,final,row['group']);self.screw_done.append(name)
        self.motion('RA3',app,'RETRACT '+name,True)
        self.extra=[]
        if self.task in ['M5_FASTEN','M6_FASTEN']:
            for op in reversed(transfer_ops):
                goal=self.nr['RA3'].fk(op['qs'][0]) if 'linear_sample_mm' in op else op['qs'][0]
                self.motion('RA3',goal,'沿已检查路线退出 '+name,'linear_sample_mm' in op)
        self.home('RA3')
        self.ops.append({'kind':'screw_complete','item':name,'duration_s':.05,'label':'紧固完成 '+name})
        print('SCREW_PLANNED',len(self.screw_done),name,flush=True)
    def fastening(self,process):
        self.task=process+'_FASTEN';self.ops=[]
        rows=[row for row in self.screws if row['task_id']==process]
        self.screw_roll_deg=90 if process in ['M5','M6'] else 30
        self.hole_approach_mm=30 if process=='M5' else 140 if process=='M6' else 60
        self.tool(int(rows[0]['hex_bit_mm']))
        original_fixture=self.fixture.PoseAbs();chosen=None
        C=Mat([[0,0,1,0],[1,0,0,0],[0,1,0,0],[0,0,0,1]])
        held=invH(C*rotz(math.radians(self.screw_roll_deg)))*transl(-1.8,0,0)
        for angle in ([] if process in ['M5','M6'] else [0,math.pi,-math.pi/2,math.pi/2,math.pi/3,-math.pi/3]):
            try:
                for row in rows:
                    target=original_fixture*rotz(angle)*Mat(self.final[row['group']]['pose'])*Mat(row['native_transform'])*invH(held)
                    self.nr['RA3'].solve(target,self.homes['RA3'],True)
                    self.nr['RA3'].solve(target*transl(0,0,-(self.hole_approach_mm+MODEL['illustrative_feed_mm'])),self.homes['RA3'],True)
                chosen=angle;break
            except RuntimeError:pass
        tilt=None;m6_pose=None
        if process=='M6':
            plan=read(DEMO/'data/M6_adapter_candidate.json');m6_pose=plan
            yawed=original_fixture*rotz(plan['yaw'])
            lifted=transl(0,plan['dy'],plan['lift'])*yawed
            candidate=transl(0,plan['dy'],plan['lift'])*original_fixture*transl(0,0,-15)*rotx(plan['angle'])*rotz(plan['yaw'])*transl(0,0,15)
            self.fixture_index(yawed,'M6侧孔访问前产品平面分度')
            self.fixture_motion(lifted,'概念工装抬升并移到桌面后侧')
            self.fixture_motion(candidate,'概念工装倾斜45度开放M6深孔')
            chosen=0
        if chosen is None:
            for height in ([160,180,200,250] if process=='M6' else [200,250,300]):
                for angle in [math.pi/2,-math.pi/2]:
                    candidate=tilted_fixture(original_fixture,height,angle)
                    try:
                        for row in rows:
                            target=candidate*Mat(self.final[row['group']]['pose'])*Mat(row['native_transform'])*invH(held)
                            self.nr['RA3'].solve(target,self.homes['RA3'],True)
                            self.nr['RA3'].solve(target*transl(0,0,-(self.hole_approach_mm+MODEL['illustrative_feed_mm'])),self.homes['RA3'],True)
                        tilt=(height,angle,candidate);break
                    except RuntimeError:pass
                if tilt:break
            if tilt is None:raise RuntimeError('Batch target unreachable after in-plane and supported trunnion candidates')
            self.fixture_motion(transl(0,0,tilt[0])*original_fixture,'概念升降工装抬升')
            self.fixture_motion(tilt[2],'概念工装翻转以开放侧向孔位')
            chosen=0

        if abs(chosen)>1e-8:self.fixture_index(original_fixture*rotz(chosen),'外装紧固访问前的概念工装分度')
        for row in rows:self.screw_one(row)
        if tilt:
            self.fixture_motion(transl(0,0,tilt[0])*original_fixture,'概念工装翻回水平')
            self.fixture_motion(original_fixture,'概念升降工装复位')
        if m6_pose:
            self.fixture_motion(lifted,'M6工装翻回水平')
            self.fixture_motion(yawed,'M6工装下降并回到中心')
            self.fixture_index(original_fixture,'M6产品平面分度复位')
        if process=='M6':self.tool(3)
        if process in ['M3','M6']:self.clamp(process)
        if abs(chosen)>1e-8:self.fixture_index(original_fixture,'外装紧固后工装返回')
        self.actions[self.task]={'ops':self.ops,'duration_s':sum(x['duration_s'] for x in self.ops),'status':'PATH_PRECOMPUTED'}
        self.persist()
    def clamp(self,process):
        rows=self.c.read('Rev2_Tool_And_Clamp_Contract.json')['clamp_actions']
        rows=rows[:2] if process=='M3' else rows[2:]
        group='Lead Screw Motor' if process=='M3' else 'Legacy6_M6_Worm_Motor_Mount_Coupling'
        for index,row in enumerate(rows,1):
            native=np.eye(4);native[:3,:3]=np.array(row['R_native_from_tool']);native[:3,3]=row['tool_tip_native_mm']
            target=self.world_final(group)*Mat(native.tolist())*rotx(math.pi)
            if process=='M6' and index==2:
                from .fixture_clamp import definition,execute as fixture_execute,BIT as fixture_bit,GROUP as fixture_group
                self.exchange.select();self.items={x.Name():x for x in self.r.ItemList()};self.nr['RA3']=NumericalRobot(self.robots['RA3'])
                self.spindle=self.items['Screwdriver_Axis'];self.spindle_origin=self.spindle.Pose()
                self.ops.append({'kind':'concept_tool','tool':None,'duration_s':MODEL['concept_tool_exchange_s'],'label':'RA3返回原工具并留在安全位置，夹具内部驱动头开始局部示意'})
                op=definition(target)
                def check_local_tip():
                    self.r.Update()
                    if self.r.Collisions():raise RuntimeError('Concept fixture working tip collides with non-target geometry '+str([[a.Name(),b.Name(),i,j] for a,b,i,j in self.r.CollisionPairs()]))
                self.v.apply_map(self.r)
                for a,b,i,j in self.permanent:self.r.setCollisionActivePair(0,self.items[a],self.items[b],i,j)
                op['sampled_validation']=fixture_execute(self.r,op,checker=check_local_tip)
                self.items={x.Name():x for x in self.r.ItemList()};self.add_contact(fixture_bit,fixture_group,'socket/clamp','Explicit conceptual fixture-tip to current NEZI socket; fully withdrawn and parked before product output; no RA3 access validation')
                self.ops.append(op);self.ops.append({'kind':'clamp_complete','clamp_id':process+'_H2P5_'+str(index),'duration_s':.1,'label':'夹具局部夹紧动画完成；不消耗库存；非RA3运动验证'})
                self.checks.append({'task':self.task,'label':op['label'],'status':'FIXTURE_TIP_SAMPLED_CLEAR','RA3_path_status':'NOT_VERIFIED_OBSTRUCTED'});continue
            tool=angled_tool(target)
            self.spindle=self.exchange.select(tool);self.spindle_origin=self.spindle.Pose()
            self.items={x.Name():x for x in self.r.ItemList()};self.nr['RA3']=NumericalRobot(self.robots['RA3'])
            self.ops.append({'kind':'concept_tool','tool':tool.rows,'duration_s':MODEL['concept_tool_exchange_s'],'label':'概念H2.5角度头换装 '+str(index),'assumption':'SIMULATION_ASSUMED external tool exchange at safe waiting pose; 300mm stem and 50mm angled head; original driver retained in demo parking position; physical locking/load/stiffness NOT_VALIDATED'})
            app=target*transl(0,0,-40);self.extra=[]
            self.add_contact(BODY_NAME,BIT_NAME,'concept_tool_active','Concept head-to-bit mounting interface')
            self.add_contact(BODY_NAME,'RA3_PiPER','concept_tool_active','Concept holder seated on flange',ib=6)
            self.motion('RA3',app,'H2.5夹紧点接近 '+str(index))
            self.add_contact(BIT_NAME,group,'H2.5_socket/clamp','Current 2.5mm hexagonal concept bit engaged with existing NEZI socket; body and all non-target geometry remain checked')
            self.motion('RA3',target,'H2.5孔对准 '+str(index),True)
            self.wait('H2.5示意锁紧就位',MODEL['clamp_settle_s'])
            self.motion('RA3',target,'H2.5原位旋转 '+str(index),True,True)
            self.motion('RA3',app,'H2.5退出 '+str(index),True)
            self.extra=[];self.home('RA3')
            self.ops.append({'kind':'clamp_complete','clamp_id':process+'_H2P5_'+str(index),'duration_s':.1,'label':'原位夹紧示意完成；不消耗外装库存'})
        if self.exchange.active:
            self.exchange.select();self.items={x.Name():x for x in self.r.ItemList()}
            self.spindle=self.items['Screwdriver_Axis'];self.spindle_origin=self.spindle.Pose();self.nr['RA3']=NumericalRobot(self.robots['RA3'])
            self.ops.append({'kind':'concept_tool','tool':None,'duration_s':MODEL['concept_tool_exchange_s'],'label':'概念换装结束，恢复原H3/H4/H5工具'})
    def fixture_motion(self,target,label):
        self.positioner.prepare();self.items={x.Name():x for x in self.r.ItemList()}
        self.add_contact(POST,'Fixture_Carrier_CONCEPT','support/installed','Concept trunnion column supports plate edge; no product contact permitted',True)
        self.add_contact(POST,'Central_Worktable_OFFICIAL_LIBRARY_400x360x750','support/installed','Concept lift column seated on fixed table',True)
        start=self.fixture.PoseAbs();distance,angle=pose_error(start,target)
        count=max(2,math.ceil(distance/3)+1,math.ceil(angle/2)+1)
        poses=[interp_pose(start,target,float(u)).rows for u in np.linspace(0,1,count)]
        with self.Scope(self.r,[],f'Demo_Trunnion_{self.task}_{len(self.ops)}',exceptions=self.permanent+self.extra,movable_objects=[self.fixture.Name(),POST]):
            for pose in poses:
                self.positioner.set(Mat(pose));self.r.Update()
                if self.r.Collisions():raise RuntimeError('Trunnion collision '+str([[a.Name(),b.Name(),i,j] for a,b,i,j in self.r.CollisionPairs()]))
        self.ops.append({'kind':'fixture_motion','frame':self.fixture.Name(),'poses':poses,'duration_s':max(duration(distance,100,300),duration(angle,60,180)),'label':label,'assumption':'SIMULATION_ASSUMED supported lift/tilt trunnion at X2150; fixed table; 100mm/s lift and 60deg/s tilt; no load/stiffness or manufactured-fixture claim','sample_mm':distance/(count-1),'sample_deg':angle/(count-1)})
        self.checks.append({'task':self.task,'label':label,'samples':count,'status':'SAMPLED_CLEAR'})
    def fixture_index(self,target,label):
        self.r.Update()
        fixed_supports=['Fixture_Carrier_CONCEPT']
        for name in fixed_supports:
            obj=self.items[name]
            if obj.Parent().item==self.fixture.item:obj.setParentStatic(self.fixture.Parent())
        initial=self.fixture.PoseAbs();angle=pose_error(initial,target)[1];count=max(2,math.ceil(angle/2)+1)
        poses=[interp_pose(initial,target,float(u)).rows for u in np.linspace(0,1,count)]
        with self.Scope(self.r,[],f'Demo_Index_{self.task}_{len(self.ops)}',exceptions=self.permanent+self.extra,movable_objects=[self.fixture.Name()]):
            for pose in poses:
                self.fixture.setPoseAbs(Mat(pose));self.r.Update()
                if self.r.Collisions():raise RuntimeError('Fixture indexing collision '+str([[a.Name(),b.Name(),i,j] for a,b,i,j in self.r.CollisionPairs()]))
        self.ops.append({'kind':'fixture_index','frame':self.fixture.Name(),'poses':poses,'fixed_supports':fixed_supports,'duration_s':duration(angle,60,180),'label':label,'assumption':'SIMULATION_ASSUMED in-plane product indexing on a fixed support plate; existing CAD relative geometry preserved; no manufactured rotary fixture claim','sample_deg':angle/(count-1)})
        self.checks.append({'task':self.task,'label':label,'samples':count,'status':'SAMPLED_CLEAR','max_index_step_deg':angle/(count-1)})
    def output(self):
        self.task='OUTPUT_LOAD';self.ops=[];self.extra=[]
        frame=self.r.Item('Demo_Finished_Product')
        if not frame.Valid():frame=self.r.AddFrame('Demo_Finished_Product',self.fixture.Parent())
        frame.setPoseAbs(self.fixture.PoseAbs());frame.setVisible(False);self.r.Update();self.items[frame.Name()]=frame
        self.ops.append({'kind':'product_group','name':frame.Name(),'pose':frame.PoseAbs().rows,'members':list(self.installed),'duration_s':.1,'label':'已装组件组成刚性成品'})
        for name in self.installed:self.items[name].setParentStatic(frame)
        diagnosis=self.c.read('Finished_Product_Grasp_Diagnosis.json')
        W=Mat(next(x['tcp_world'] for x in diagnosis['candidates'] if x.get('grasped_component')=='Adapter Platform' and not x.get('open_tool_product_contacts')))
        W[2,3]=self.items['Adapter Platform'].setParam('BoundingBox')['max'][2];app=transl(0,0,180)*W
        rb=self.robots['RA2'];raw=np.array(rb.SolveIK_All(invH(rb.PoseAbs())*app,rb.PoseTool(),eye(4)).rows)
        qs=[q[:6].tolist() for q in raw.T if q[2]>0 and q[4]<0 and np.all(q[:6]>=self.nr['RA2'].lo) and np.all(q[:6]<=self.nr['RA2'].hi)]
        if not qs:raise RuntimeError('No upright product pickup branch')
        self.motion('RA2',qs[0],'成品抓取接近');self.motion('RA2',W,'成品抓取对准',True)
        self.gripping_contacts('Worm Gear','RA2')
        held=self.attach(frame.Name(),'RA2')
        self.motion('RA2',app,'成品抬起',True)
        carrier=self.items['Conveyor_Output_CarrierPlate_CONCEPT'];bb=carrier.setParam('BoundingBox');center=(np.array(bb['min'])+bb['max'])/2
        goal=transl(float(center[0]),float(center[1]),float(bb['max'][2]));place=goal*invH(held);above=transl(0,0,180)*place
        self.motion('RA2',above,'成品向出料带平移',True)
        self.add_contact('Base Plat',carrier.Name(),'output_seating/installed','Finished product supported on output carrier',True)
        self.motion('RA2',place,'成品放至出料带',True);self.release(frame.Name(),goal,carrier.Name())
        self.motion('RA2',above,'成品释放退出',True);self.extra=[];self.home('RA2')
        self.actions[self.task]={'ops':self.ops,'duration_s':sum(x['duration_s'] for x in self.ops),'status':'PATH_PRECOMPUTED'};self.persist()
        self.task='OUTPUT_CONVEY';self.ops=[];self.axis('Conveyor_Output',830,'成品送出工作区')
        self.actions[self.task]={'ops':self.ops,'duration_s':sum(x['duration_s'] for x in self.ops),'status':'PATH_PRECOMPUTED'};self.persist()
    def persist(self):
        save(DEMO/'data/trajectory_cache.json',{'geometry_code_hashes':geometry_code_hashes(),'parameter_hash':parameter_hash(),'scene_hash':sha256(self.b.baseline),'layout_sha256':sha256(DEMO/'data/layout_spec.json'),'actions':self.actions,'installed':self.installed,'screws':self.screw_done,'status':'PRECOMPUTING','evidence_level':'ASSEMBLY_DEMO / MODEL_ESTIMATED','collision_sampling':'Sampled geometry only, not continuous collision guarantee'})
        save(DEMO/'data/intended_contacts.json',self.contacts)
    def restore_compiled_action(self,name,action,contacts):
        """Precomputation-only state reconstruction from a checked unchanged cache."""
        self.task=name
        for op in action['ops']:
            self.r.Update()
            if op['kind'] in ['motion','axis']:self.items[op['axis']].setJoints(op['qs'][-1])
            elif op['kind']=='tool':
                driver_adapter(self.r,op.get('mount_adapter'))
                driver_extension(self.r,op.get('extension_mm',0),float(op['mode'][1:]));self.items={x.Name():x for x in self.r.ItemList()};self.nr['RA3']=NumericalRobot(self.robots['RA3'])
                self.items['H4_Telescopic_Sleeve_CONCEPT'].setJoints([op['h4']]);self.items['H5_Telescopic_Sleeve_CONCEPT'].setJoints([op['h5']])
            elif op['kind']=='attach':self.items[op['item']].setParentStatic(self.items[op['parent']])
            elif op['kind']=='release':
                self.items[op['item']].setParentStatic(self.items[op['parent']]);self.items[op['item']].setPoseAbs(Mat(op['final']))
            elif op['kind']=='screw_complete':self.screw_done.append(op['item'])
            elif op['kind']=='fixture_clamp':
                from .fixture_clamp import execute as fixture_execute
                fixture_execute(self.r,op);self.items={x.Name():x for x in self.r.ItemList()}
            elif op['kind']=='fixture_motion':
                self.positioner.prepare();self.items={x.Name():x for x in self.r.ItemList()};self.positioner.set(Mat(op['poses'][-1]))
            elif op['kind']=='fixture_index':
                for part in op.get('fixed_supports',[]):
                    obj=self.items[part]
                    if obj.Parent().item!=self.fixture.Parent().item:obj.setParentStatic(self.fixture.Parent())
                self.items[op['frame']].setPoseAbs(Mat(op['poses'][-1]))
        if action.get('placement'):self.installed.append(action['placement'])
        for row in contacts:
            if row['task']==name:
                self.contacts.append(row)
                if 'installed' in row['phase']:
                    self.permanent.append((*row['objects'],*row['links']))
        self.extra=[];self.actions[name]=action;self.full_check()
        print('REUSED_CHECKED_CACHE',name,flush=True)

def compile_demo(limit='M1'):
    b=prepare()
    with b.ownership():
        b.connect();b.reset()
        with copied_helpers(b) as (c,v,s):
            p=Planner(b,c,v,s)
            cached=read(DEMO/'data/trajectory_cache.json') if (DEMO/'data/trajectory_cache.json').exists() else {}
            cached_contacts=read(DEMO/'data/intended_contacts.json') if (DEMO/'data/intended_contacts.json').exists() else []
            can_reuse=cached.get('geometry_code_hashes')==geometry_code_hashes() and cached.get('parameter_hash',parameter_hash())==parameter_hash() and cached.get('scene_hash')==sha256(b.baseline) and cached.get('layout_sha256')==sha256(DEMO/'data/layout_spec.json')
            try:
                for proc in p.process:
                    if proc.get('process') not in ['BASE']+['M'+str(i) for i in range(1,9)]:continue
                    name=proc['process']
                    if can_reuse and name in cached['actions']:p.restore_compiled_action(name,cached['actions'][name],cached_contacts)
                    else:p.placement(proc)
                    if name!='BASE':
                        if can_reuse and name+'_FASTEN' in cached['actions']:p.restore_compiled_action(name+'_FASTEN',cached['actions'][name+'_FASTEN'],cached_contacts)
                        else:p.fastening(name)
                    if proc['process']==limit:break
                if limit=='M8':p.output()
                p.persist()
            except Exception as ex:
                p.persist();failure={'task':p.task,'error':str(ex),'traceback':traceback.format_exc()}
                save(DEMO/'data/animation_blocker.json',failure)
                save(DEMO/'data/failures'/(datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.json'),failure);raise
            finally:b.reset();b.disconnect()

if __name__=='__main__':
    import argparse
    args=argparse.ArgumentParser();args.add_argument('--through',default='M1');compile_demo(args.parse_args().through)
