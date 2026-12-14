"""Register only checked alternative macros; retain all assembly requirements."""
from .common import *
from .parameters import parameter_hash
import copy,yaml

def build():
    cache=read(DEMO/'data/trajectory_cache.json');p=ROOT/'config/assembly_demo_v2_900s.yaml'
    scene=yaml.safe_load(p.read_text(encoding='utf-8'))
    scene['actions']=[a for a in scene['actions'] if a['action_id']<25]
    scene.update(version='2.0.0',MODEL_READY=True,ANIMATION_READY=False,blockers=[],required_action_groups={},
        trajectory_hash=cache['trajectory_hash'],candidate_status='SAMPLED_DEMO_PATHS; full replay acceptance recorded separately',
        timing_method='FK continuous path speed; 70% declared simulation references; no GUI/API latency included',
        old_scenario='assembly_demo_v1',old_model_resume_allowed=False)
    scene['required_action_ids']=[a['action_id'] for a in scene['actions'] if a['kind']!='wait']
    for a in scene['actions']:
        if a['name'] in cache['actions']:
            macro=cache['actions'][a['name']]
            a['duration_model']['duration_s']=macro['duration_s']
            a['duration_model']['basis']='Accepted scene-specific geometry with FK velocity/acceleration profile at 70% model references'
            a['duration_model']['measurement_scope']='Complete macro including transfer, pickup, tool, feeder, local fastening, retract and actual safe end pose'
            a['duration_source']='working_stations/assembly_demo_v2_900s/data/trajectory_cache.json'
            a['program_or_callable']='src.demo_v2.playback.play'
            a['path_evidence']=a['duration_source']+'#'+a['name']
            a['cache_key']=a['name'];a['route_id']='direct_or_required_corridor'
            if a['robot_id']:a['start_state_requirements']['position']='HOME'
            else:a['start_state_requirements'].pop('position',None)
            a['trajectory_state_key']={'geometry':cache['trajectory_hash'],'macro':a['name'],'tool_history':'explicit cached operations',
                'payload':'empty at macro boundary; Attach/Release tracked within macro','conveyors':'exact cached joint start and end','assembly_prefix':a['task_id']}
        if a['name']=='M5_FASTEN':a['tool_id']=['H3']
        if a['name']=='M6_FASTEN':a['tool_id']=['H4','H3','H2.5_CONCEPT'];a['tool_sequence_note']='H4 external screws, H2.5 concept clamp, return H3; CAD head types unchanged'
    for key,macro in cache.get('alternatives',{}).items():
        original=next(a for a in scene['actions'] if a['name']==macro['contact_task'])
        group=original['task_id']+'_route';original['alternative_group']=group
        alt=copy.deepcopy(original);alt.update(action_id=len(scene['actions']),name=key,cache_key=key,route_id='upper_clearance')
        alt['duration_model']['duration_s']=macro['duration_s'];alt['path_evidence']=alt['duration_source']+'#alternatives/'+key
        alt['trajectory_state_key']['macro']=key
        scene['actions'].append(alt);scene['required_action_groups'][group]=[original['action_id'],alt['action_id']]
        scene['required_action_ids'].remove(original['action_id'])
        # Fixed rule is not deliberately handicapped: the faster legitimate route
        # retains the original low ID. Both choices remain visible to the learner.
        if macro['duration_s']<original['duration_model']['duration_s']:
            i,j=original['action_id'],alt['action_id'];original['action_id'],alt['action_id']=j,i
        original['priority']=alt['priority']=min(original['action_id'],alt['action_id'])
    scene['actions'].sort(key=lambda a:a['action_id'])
    # Failure must remain worse than any complete route combination.
    scene['reward']['failure_penalty']=max(scene['reward']['failure_penalty'],10)
    p.write_text(yaml.safe_dump(scene,allow_unicode=True,sort_keys=False),encoding='utf-8')
    print('SCENARIO',len(scene['tasks']),'tasks',len(scene['actions']),'actions',len(scene['required_action_groups']),'choice groups')
    return scene
if __name__=='__main__':build()
