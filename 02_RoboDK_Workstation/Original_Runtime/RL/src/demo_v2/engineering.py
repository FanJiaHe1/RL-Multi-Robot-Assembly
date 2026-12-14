"""Course-level path/profile optimization on an independent RoboDK station."""
from .planner import *
from .fixture_clamp import definition as clamp_definition,execute as clamp_execute
import copy,collections

RESULT=Path(read(DEMO/'data/session_root.json')['result_folder'])

def derivatives(qs,points=4001):
    """Analytic dq/du and d2q/du2 of the SAME cubic+quintic playback curve.

    Dense u samples plus both sides of every cubic knot. These are numerical
    bounds with a declared 1% time margin, not a continuous safety certificate.
    """
    q=np.asarray(qs,float);m=path_tangents(q);n=len(q)-1
    dense=np.linspace(0,1,40001);blend=10*dense**3-15*dense**4+6*dense**5
    knots=np.linspace(0,1,n+1)
    knot_u=np.interp(knots,blend,dense)
    u=np.unique(np.clip(np.r_[np.linspace(0,1,max(points,n*12+1)),knot_u-1e-10,knot_u,knot_u+1e-10],0,1))
    s=10*u**3-15*u**4+6*u**5;sd=30*u**2*(1-u)**2;sdd=60*u*(1-u)*(1-2*u)
    v=s*n;i=np.minimum(n-1,v.astype(int));f=(v-i)[:,None]
    a,b=q[i],q[i+1];m0,m1=m[i],m[i+1]
    p1=((6*f*f-6*f)*a+(3*f*f-4*f+1)*m0+(-6*f*f+6*f)*b+(3*f*f-2*f)*m1)*n
    p2=((12*f-6)*a+(6*f-4)*m0+(-12*f+6)*b+(6*f-2)*m1)*n*n
    return u,p1*sd[:,None],p2*sd[:,None]**2+p1*sdd[:,None]

def retime(op,nr=None,approach=None,exact=True):
    op=copy.deepcopy(op);kind=op['kind']
    if kind=='motion':
        near=op.get('approach',True) if approach is None else approach
        linear=op.get('linear_sample_mm',0)*(len(op['qs'])-1)
        if exact:
            _,v,a=derivatives(op['qs'])
            t=max(.04,np.max(abs(v))/70,math.sqrt(float(np.max(abs(a)))/MODEL['joint_acceleration_deg_s2']))
            if linear:t=max(t,duration(linear,35 if near else 210,300))
            elif nr is not None:
                # Dense geometric samples bound TCP speed for joint transfer too.
                tcp=np.array([nr.fk(q).Pos() for q in op['qs']])
                _,tv,ta=derivatives(tcp)
                t=max(t,float(np.max(np.linalg.norm(tv,axis=1)))/210,math.sqrt(float(np.max(np.linalg.norm(ta,axis=1)))/300))
                op['tcp_samples']=tcp.tolist()
            t*=1.01
        else:t=timed_path(op['qs'],linear,approach=near)
        if op.get('spindle_turns'):t=max(t,1.875*abs(op['spindle_turns'])/(420/60))
        op.update(duration_s=float(t),approach=near,speed_reference_pct=70,
                  timing_basis='Analytic derivatives of the displayed cubic/quintic curve, sampled at knots and dense time, 1% duration margin' if exact else 'V1 conservative profile at 70% reference')
    elif kind=='fixture_clamp':op=clamp_definition(Mat(op['target']))
    return op

def phase(op):
    k=op['kind'];s=op.get('label','')
    if k=='axis':return '成品输出' if op['axis']=='Conveyor_Output' else '供料索引'
    if k=='attach':return '夹爪/取钉保持'
    if k=='release':return '释放'
    if k in ['tool','concept_tool']:return '换工具'
    if k in ['fixture_motion','fixture_index']:return '工装升降/倾转'
    if k=='fixture_clamp':return '原位夹紧'
    if k!='motion':return '完成状态/必要停留'
    if op.get('spindle_turns'):return '孔位内拧紧'
    if '安全等待' in s or '回程' in s:return '返回安全位或Home'
    if any(x in s for x in ['PICK_APPROACH','PICK_SOCKET','抓取接近','抓取轴向','抓取对准']):return '抓取接近'
    if any(x in s for x in ['INSERT_START','HOLE_APPROACH','装配轴向','放至出料带']):return '对孔/装配接近'
    if any(x in s for x in ['RETRACT','PICK_LIFT','退出','退刀','抬起']):return '撤离'
    return '带料/空载转移'

def breakdown(cache,suffix):
    rows=[];screws=[]
    for task,action in cache['actions'].items():
        local=0
        current=None;pieces=[]
        for index,op in enumerate(action['ops']):
            rows.append({'task':task,'step':index,'phase':phase(op),'label':op.get('label'),'kind':op['kind'],
                         'start_s':local,'duration_s':op['duration_s'],'end_s':local+op['duration_s'],
                         'robot':op.get('robot'),'evidence_level':'MODEL_ESTIMATED'})
            local+=op['duration_s']
            if op['kind']=='axis' and op['axis'].startswith('Screw_'):pieces=[]
            pieces.append(op)
            if op['kind']=='screw_complete':
                totals=collections.defaultdict(float)
                for x in pieces:totals[phase(x)]+=x['duration_s']
                # Near-hole alignment segment, synchronous insertion and release.
                screw_local=sum(x['duration_s'] for x in pieces if x.get('local_fastening') or x.get('spindle_turns') or x['kind']=='release')
                screws.append({'task':task,'screw_id':op['item'],**totals,'local_fastening_s':screw_local,
                               'local_boundary':'near-hole alignment (where explicitly segmented), synchronous feed/rotation, release',
                               'complete_transport_cycle_s':sum(x['duration_s'] for x in pieces),'local_le_5s':screw_local<=5})
                pieces=[]
    csv_write(RESULT/('各工序耗时'+suffix+'.csv'),rows);csv_write(RESULT/('各螺钉分段耗时'+suffix+'.csv'),screws)
    return rows,screws

class Optimizer:
    def __init__(self,p,contacts):
        self.p=p;self.r=p.r;self.contacts=contacts;self.completed=[];self.changes=[];self.checks=[]
        self.active=[];self.tool_signature=None;self.held=None;self.mode='H3';self.alternatives={}
    def contact_map(self,task):
        self.p.task=task;self.p.v.apply_map(self.r);self.active=[]
        for row in self.contacts:
            if row['task']==task or (row['task'] in self.completed and 'installed' in row['phase']):
                a,b=row['objects'];i,j=row['links']
                aa,bb=self.r.Item(a),self.r.Item(b)
                if aa.Valid() and bb.Valid():self.r.setCollisionActivePair(0,aa,bb,i,j);self.active.append((a,b,i,j))
    def apply(self,op):
        p=self.p;k=op['kind'];r=self.r
        if k in ['motion','axis']:p.items[op['axis']].setJoints(op['qs'][-1])
        elif k=='tool':
            driver_adapter(r,op.get('mount_adapter'));driver_extension(r,op.get('extension_mm',0),float(op['mode'][1:]))
            p.items={x.Name():x for x in r.ItemList()};p.nr['RA3']=NumericalRobot(p.robots['RA3'])
            p.items['H5_Telescopic_Sleeve_CONCEPT'].setJoints([0]);p.items['H4_Telescopic_Sleeve_CONCEPT'].setJoints([op['h4']]);p.items['H5_Telescopic_Sleeve_CONCEPT'].setJoints([op['h5']]);self.mode=op['mode']
        elif k=='concept_tool':
            p.exchange.select(op['tool']);p.items={x.Name():x for x in r.ItemList()};p.nr['RA3']=NumericalRobot(p.robots['RA3']);self.tool_signature=None
        elif k=='attach':p.items[op['item']].setParentStatic(p.items[op['parent']]);self.held=op['item']
        elif k=='release':
            p.items[op['item']].setParentStatic(p.items[op['parent']]);p.items[op['item']].setPoseAbs(Mat(op['final']));self.held=None
        elif k=='fixture_clamp':clamp_execute(r,op);p.items={x.Name():x for x in r.ItemList()}
        elif k=='fixture_motion':p.positioner.prepare();p.items={x.Name():x for x in r.ItemList()};p.positioner.set(Mat(op['poses'][-1]))
        elif k=='fixture_index':
            for name in op.get('fixed_supports',[]):p.items[name].setParentStatic(p.fixture.Parent())
            p.items[op['frame']].setPoseAbs(Mat(op['poses'][-1]))
        elif k=='product_group':
            frame=r.AddFrame(op['name'],r.ItemList(ITEM_TYPE_STATION)[0]);frame.setPoseAbs(Mat(op['pose']));r.Update();p.items[op['name']]=frame
            for name in op['members']:p.items[name].setParentStatic(frame)
        r.Update()
    def check(self,op,label):
        rb=self.p.items[op['axis']];old=rb.Joints().list();pairs=[]
        exceptions=list(self.active)
        if self.held is None and op.get('robot')=='RA3':
            screw_names={x['rdk_name'] for x in self.p.screws}
            tool_parts={n for n in self.p.items if n.startswith(('H3_','H4_','H5_','Adaptive_Bit_','Demo_Driver_','Screwdriver_'))}
            exceptions=[x for x in exceptions if not ((x[0] in screw_names or x[1] in screw_names) and (x[0] in tool_parts or x[1] in tool_parts))]
        with self.p.Scope(self.r,[op['axis']],label,exceptions=exceptions):
            for index,q in enumerate(op['qs']):
                rb.setJoints(q);self.r.Update()
                if self.r.Collisions():pairs=[[a.Name(),b.Name(),i,j] for a,b,i,j in self.r.CollisionPairs()];break
        rb.setJoints(old);self.r.Update()
        self.checks.append({'task':self.p.task,'label':label,'samples':len(op['qs']),'held':self.held,'tool_mode':self.mode,
            'start':op['qs'][0],'end':op['qs'][-1],'status':'COLLISION' if pairs else 'SAMPLED_CLEAR','collision_pairs':pairs})
        csv_write(RESULT/'engineering/Path_Candidates.csv',self.checks)
        return not pairs
    def split(self,op):
        if op['kind']!='motion':return [retime(op)]
        nr=self.p.nr[op['robot']];qs=np.array(op['qs']);length=op.get('linear_sample_mm',0)*(len(qs)-1);label=op.get('label','')
        toward=any(x in label for x in ['PICK_SOCKET','INSERT_START','抓取轴向接近','装配轴向就位','成品抓取对准','成品放至出料带'])
        away=any(x in label for x in ['PICK_LIFT','RETRACT','抬起工件','装配退刀','成品抬起','成品释放退出'])
        if not length or length<=25 or op.get('spindle_turns') or not (toward or away):
            near=bool(op.get('spindle_turns') or (length and ('H2.5' in label or length<=25)))
            return [retime(op,nr,near)]
        n=len(qs)-1;count=max(1,math.ceil(20/op['linear_sample_mm']));cut=n-count if toward else count
        out=[]
        for number,(lo,hi,near) in enumerate([(0,cut,not toward),(cut,n,toward)]):
            item=copy.deepcopy(op);item['qs']=qs[lo:hi+1].tolist();item['target']=nr.fk(item['qs'][-1]).rows
            item['label']+=(' | 接触附近20mm' if near else ' | 自由转移段')
            item['source_segment']={'first':lo,'last':hi,'original_samples':len(qs)}
            item['local_fastening']=bool(toward and near and 'INSERT_START' in label)
            out.append(retime(item,nr,near))
        return out
    def action(self,name,action):
        self.contact_map(name);out=[];deferred=[];shortcut_count=0;ops=action['ops'];alternative=None
        for index,original in enumerate(ops):
            op=copy.deepcopy(original);kind=op['kind']
            if kind=='motion' and '安全等待' in op.get('label','') and op.get('robot')=='RA3' and any(x.get('label','').startswith('PICK_APPROACH') for x in ops[index+1:]):
                deferred.append(op);continue
            if kind=='tool':
                signature=json.dumps({k:op.get(k) for k in ['mode','h4','h5','extension_mm','mount_adapter']},sort_keys=True)
                if signature==self.tool_signature:
                    self.changes.append({'task':name,'change':'unchanged_tool_mode_held','old_s':op['duration_s'],'new_s':0,'label':op.get('label')});continue
                self.tool_signature=signature
            if kind=='axis' and deferred and not self.check(op,'feeder_with_retracted_robot_'+name+'_'+str(index)):
                for home_op in deferred:
                    if not self.check(home_op,'home_before_feeder_'+name+'_'+str(index)):raise RuntimeError('No clear feeder transition')
                    out.extend(self.split(home_op));self.apply(home_op)
                deferred=[]
            if kind=='motion' and deferred:
                current=self.p.robots[op['robot']].Joints().list()
                candidate=copy.deepcopy(op);candidate['qs']=joint_samples(current,op['qs'][-1],1)
                candidate.pop('linear_sample_mm',None);candidate.pop('orientation_sample_deg',None)
                candidate['label']='已退刀后直接转移到下一取钉接近位';candidate['target']=self.p.nr[op['robot']].fk(candidate['qs'][-1]).rows
                if self.check(candidate,'direct_after_retract_'+name+'_'+str(index)):
                    candidate=retime(candidate,self.p.nr[op['robot']],False)
                    if alternative is None and name in ['M1_FASTEN','M5_FASTEN','M7_FASTEN','M8_FASTEN']:
                        # Real alternative: first rise 40 mm in world Z to clear
                        # the nearby fixture, then transfer to the same feeder.
                        # It is independently solved/checked; no fabricated cost.
                        nr=self.p.nr[op['robot']];start=nr.fk(current);raised=Mat(start.rows);pos=start.Pos();pos[2]+=40;raised.setPos(pos)
                        try:
                            up,meta=nr.linear(current,raised,step_mm=2)
                            upper=copy.deepcopy(candidate);upper['qs']=up+joint_samples(up[-1],candidate['qs'][-1],1)[1:]
                            upper['label']='抬高40mm通过工装上方再去下一取钉位'
                            if self.check(upper,'upper_clearance_'+name+'_'+str(index)):
                                upper=retime(upper,nr,False)
                                alternative={'replace_index':len(out),'op':upper,'clearance_offset_world_z_mm':40,
                                    'state':{'q_start':current,'q_end':upper['qs'][-1],'tool':self.tool_signature,'held':self.held,'completed_tasks':list(self.completed)}}
                        except RuntimeError as ex:self.changes.append({'task':name,'change':'upper_candidate_rejected','reason':str(ex)})
                    old_s=sum(x['duration_s'] for x in deferred)+op['duration_s']
                    self.changes.append({'task':name,'change':'remove_intermediate_home','old_s':old_s,'new_s':candidate['duration_s'],'start':current,'end':candidate['qs'][-1]})
                    op=candidate;shortcut_count+=1
                else:
                    for home_op in deferred:
                        if not self.check(home_op,'retained_home_'+name+'_'+str(index)):raise RuntimeError('Retained HOME path no longer clear')
                        out.extend(self.split(home_op));self.apply(home_op)
                deferred=[]
            if kind=='motion':
                q0=self.p.items[op['axis']].Joints().list()
                if max(abs(np.array(q0)-op['qs'][0]))>.1:raise RuntimeError('State continuity mismatch '+name+' '+op['label'])
            converted=self.split(op);out.extend(converted);self.apply(op)
        if deferred:raise RuntimeError('Unconsumed return-to-home')
        self.completed.append(name)
        if action.get('placement'):self.p.installed.append(action['placement'])
        value={**copy.deepcopy(action),'ops':out,'duration_s':sum(x['duration_s'] for x in out),'shortcut_count':shortcut_count,'status':'PROFILE_AND_SHORTCUT_PRECOMPUTED'}
        if alternative:
            alt=copy.deepcopy(value);alt['ops'][alternative['replace_index']]=alternative['op'];alt['duration_s']=sum(x['duration_s'] for x in alt['ops']);alt['contact_task']=name;alt['route_id']='upper_clearance';alt['route_evidence']=alternative
            self.alternatives[name+'__UPPER']=alt
        save(RESULT/'engineering/Path_Changes.json',self.changes)
        print('OPTIMIZED',name,action['duration_s'],'->',value['duration_s'],'shortcuts',shortcut_count,flush=True)
        return value

def run():
    old=read(DEMO/'data/v1_original_cache.json');breakdown(old,'_修改前')
    speed=copy.deepcopy(old)
    for name,a in speed['actions'].items():
        a['ops']=[retime(o,exact=False) for o in a['ops']];a['duration_s']=sum(o['duration_s'] for o in a['ops'])
    save(DEMO/'data/v2_speed_cache.json',speed);breakdown(speed,'_V2_Speed')
    b=prepare()
    with b.ownership():
        b.connect();b.reset()
        try:
            with copied_helpers(b) as (c,v,scope):
                p=Planner(b,c,v,scope);engine=Optimizer(p,read(DEMO/'data/intended_contacts.json'));cache=copy.deepcopy(old);cache['actions']={}
                for name,action in old['actions'].items():
                    cache['actions'][name]=engine.action(name,action)
                    save(DEMO/'data/optimization_progress.json',{'completed':list(cache['actions']),'time_s':sum(x['duration_s'] for x in cache['actions'].values())})
                cache.update(geometry_code_hashes=geometry_code_hashes(),parameter_hash=parameter_hash(),layout_sha256=sha256(DEMO/'data/layout_spec.json'),timing_model='70% simulation references; split near-contact phases; analytic curve derivatives with sampled bound and 1% time margin',status='ALL_MACROS_PRECOMPUTED')
                cache['alternatives']=engine.alternatives
                cache['trajectory_hash']=hashlib.sha256(json.dumps({'actions':cache['actions'],'alternatives':cache['alternatives']},sort_keys=True).encode()).hexdigest()
                save(DEMO/'data/trajectory_cache.json',cache);breakdown(cache,'')
                save(RESULT/'工程阶段.json',{'V1_s':1657.3230970751513,'V2_Speed_s':.5+sum(a['duration_s'] for a in speed['actions'].values()),'V2_Path_s':.5+sum(a['duration_s'] for a in cache['actions'].values()),'stage':'PRECOMPUTED_NOT_YET_REPLAYED','local_target_s':5,'product_target_s':900})
                print(read(RESULT/'工程阶段.json'),flush=True)
        finally:b.reset();b.disconnect()

if __name__=='__main__':run()
