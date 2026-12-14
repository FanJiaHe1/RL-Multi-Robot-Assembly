"""Try shorter pickup/hole approach transitions using the current carried state.

Rejected candidates retain the proven original route. No objects/layout move.
"""
from .engineering import *
from .path_profile import make_profile

def retime_new(op,nr):
    tcp=[nr.fk(q).Pos() for q in op['qs']];profile=make_profile(op['qs'],tcp,False)
    op.update(tcp_samples=tcp,time_profile=profile,duration_s=profile['times'][-1],approach=False,timing_basis='Checked short transition with FK continuous speed profile')
    return op

def direct(p,first,last,label):
    item=copy.deepcopy(last);item['qs']=joint_samples(first,last['qs'][-1],1)
    for k in ['linear_sample_mm','orientation_sample_deg','source_segment','time_profile','tcp_samples']:item.pop(k,None)
    item.update(label=label,spindle_turns=0,local_fastening=False)
    return item

def run():
    cache=read(DEMO/'data/trajectory_cache.json');save(DEMO/'data/pre_short_approach_cache.json',cache)
    b=prepare();changes=[];alternatives={};old_alts=cache.get('alternatives',{})
    with b.ownership():
        b.connect();b.reset()
        try:
            with copied_helpers(b) as (c,v,scope):
                p=Planner(b,c,v,scope);e=Optimizer(p,read(DEMO/'data/intended_contacts.json'))
                for name,a in cache['actions'].items():
                    e.contact_map(name);ops=a['ops'];out=[];i=0;alt=None
                    while i<len(ops):
                        op=copy.deepcopy(ops[i]);label=op.get('label','');kind=op['kind'];used=1
                        if kind=='motion' and ('PICK_APPROACH' in label or '直接转移到下一取钉' in label) and i+1<len(ops) and 'PICK_SOCKET' in ops[i+1].get('label','') and not ops[i+1].get('approach',True):
                            candidate=direct(p,p.items[op['axis']].Joints().list(),ops[i+1],'短取钉接近：直接到轴向20mm等待位')
                            if e.check(candidate,'short_pick_'+name+'_'+str(i)):
                                op=retime_new(candidate,p.nr[op['robot']]);used=2
                        elif kind=='motion' and 'PICK_LIFT' in label and not op.get('approach',True) and i+2<len(ops) and 'HOLE_APPROACH' in ops[i+1].get('label','') and 'INSERT_START' in ops[i+2].get('label','') and not ops[i+2].get('approach',True):
                            candidate=direct(p,p.items[op['axis']].Joints().list(),ops[i+2],'带钉短转移：20mm退出位到孔上20mm对准位')
                            if e.check(candidate,'short_carry_'+name+'_'+str(i)):
                                op=retime_new(candidate,p.nr[op['robot']]);used=3
                        if used>1:
                            changes.append({'task':name,'old_labels':[x.get('label') for x in ops[i:i+used]],'new_label':op['label'],'before_s':sum(x['duration_s'] for x in ops[i:i+used]),'after_s':op['duration_s'],'held':e.held})
                        # A raised-clearance route is a genuine geometric option,
                        # not an arbitrary duration added to the same trajectory.
                        if alt is None and kind=='motion' and op['label'].startswith('短取钉接近') and name in ['M1_FASTEN','M5_FASTEN','M7_FASTEN','M8_FASTEN'] and any(x['kind']=='screw_complete' for x in out):
                            nr=p.nr[op['robot']];q0=op['qs'][0];raised=nr.fk(q0);pos=raised.Pos();pos[2]+=40;raised.setPos(pos)
                            try:
                                up,_=nr.linear(q0,raised,step_mm=2);upper=copy.deepcopy(op);upper['qs']=up+joint_samples(up[-1],op['qs'][-1],1)[1:];upper['label']='上方净空路线：先抬高40mm再去短取钉接近位'
                                if e.check(upper,'short_upper_'+name+'_'+str(i)):
                                    upper=retime_new(upper,nr);alt={'replace_index':len(out),'op':upper,'state':{'q_start':q0,'q_end':upper['qs'][-1],'held':e.held,'tool':e.mode,'assembly_prefix':name},'clearance_offset_world_z_mm':40}
                            except RuntimeError as exc:changes.append({'task':name,'rejected_upper':str(exc)})
                        if kind=='motion' and max(abs(np.asarray(p.items[op['axis']].Joints().list())-op['qs'][0]))>.1:raise RuntimeError('Short transition discontinuity '+name+' '+label)
                        out.append(op);e.apply(op);i+=used
                    a['ops']=out;a['duration_s']=sum(x['duration_s'] for x in out)
                    if alt:
                        aa=copy.deepcopy(a);aa['ops'][alt['replace_index']]=alt['op'];aa.update(contact_task=name,route_id='upper_clearance',route_evidence=alt,duration_s=sum(x['duration_s'] for x in aa['ops']));alternatives[name+'__UPPER']=aa
                    e.completed.append(name)
                    if a.get('placement'):p.installed.append(a['placement'])
                    print('SHORT',name,a['duration_s'],flush=True)
                if not alternatives:raise RuntimeError('No checked alternative route; training remains blocked')
                cache['alternatives']=alternatives;cache['geometry_code_hashes']=geometry_code_hashes()
                cache['trajectory_hash']=hashlib.sha256(json.dumps({'actions':cache['actions'],'alternatives':alternatives},sort_keys=True).encode()).hexdigest();save(DEMO/'data/trajectory_cache.json',cache)
                csv_write(RESULT/'engineering/Short_Approach_Changes.csv',changes);breakdown(cache,'')
                stages=read(RESULT/'工程阶段.json');stages['V2_Path_before_short_s']=stages['V2_Path_s'];stages['V2_Path_s']=.5+sum(x['duration_s'] for x in cache['actions'].values());save(RESULT/'工程阶段.json',stages);print(stages,flush=True)
        finally:b.reset();b.disconnect()
if __name__=='__main__':run()
