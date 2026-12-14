"""Use the actual tool-dependent FK samples to retime accepted path geometry."""
from .engineering import *
from .path_profile import make_profile
def run():
    cache=read(DEMO/'data/trajectory_cache.json');save(DEMO/'data/pre_adaptive_profile_cache.json',cache)
    audits=[];b=prepare()
    with b.ownership():
        b.connect();b.reset()
        try:
            with copied_helpers(b) as (c,v,scope):
                p=Planner(b,c,v,scope);e=Optimizer(p,read(DEMO/'data/intended_contacts.json'))
                for task,a in cache['actions'].items():
                    for index,op in enumerate(a['ops']):
                        if op['kind']=='motion':
                            tcp=op.get('tcp_samples') or [p.nr[op['robot']].fk(q).Pos() for q in op['qs']]
                            profile=make_profile(op['qs'],tcp,op.get('approach',False),op.get('spindle_turns',0))
                            op.update(tcp_samples=tcp,time_profile=profile,duration_s=profile['times'][-1],timing_basis='FK-based sampled forward/backward continuous path-speed profile, 1.5% margin')
                            audits.append({'task':task,'label':op['label'],'duration_s':op['duration_s'],'approach':op.get('approach'),**profile['audit']})
                        e.apply(op)
                    a['duration_s']=sum(o['duration_s'] for o in a['ops'])
                    print('PROFILE',task,a['duration_s'],flush=True)
                # Alternative is identical apart from one independently checked
                # empty-tool transition with already captured FK samples.
                for key,a in cache.get('alternatives',{}).items():
                    evidence=a['route_evidence'];op=evidence['op'];base=cache['actions'][a['contact_task']]
                    a['ops']=copy.deepcopy(base['ops']);op=copy.deepcopy(op)
                    profile=make_profile(op['qs'],op['tcp_samples'],False)
                    op.update(time_profile=profile,duration_s=profile['times'][-1],timing_basis='Same continuous profile; raised clearance route')
                    a['ops'][evidence['replace_index']]=op;a['duration_s']=sum(o['duration_s'] for o in a['ops'])
                    audits.append({'task':key,'label':op['label'],'duration_s':op['duration_s'],'approach':False,**profile['audit']})
                cache['geometry_code_hashes']=geometry_code_hashes();cache['trajectory_hash']=hashlib.sha256(json.dumps({'actions':cache['actions'],'alternatives':cache.get('alternatives',{})},sort_keys=True).encode()).hexdigest()
                save(DEMO/'data/trajectory_cache.json',cache);breakdown(cache,'')
                csv_write(RESULT/'engineering/Speed_Acceleration_Audit.csv',audits)
                stages=read(RESULT/'工程阶段.json');stages['V2_Path_quintic_bound_s']=stages['V2_Path_s'];stages['V2_Path_s']=.5+sum(a['duration_s'] for a in cache['actions'].values());stages['stage']='CONTINUOUS_PROFILE_PRECOMPUTED';save(RESULT/'工程阶段.json',stages);print(stages,flush=True)
        finally:b.reset();b.disconnect()
if __name__=='__main__':run()
