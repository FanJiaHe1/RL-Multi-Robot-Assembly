"""One product task model shared by baseline, DQN, PPO and animation."""
from pathlib import Path
import copy,json,math
import yaml
from .parameters import parameters,parameter_hash

def build(root):
    root=Path(root);demo=root/'working_stations/assembly_demo_v1';rev3=root/'working_stations/ra3_rev3'
    read=lambda p:json.loads(p.read_text(encoding='utf-8-sig'))
    graph=read(rev3/'config/assembly_rev3_candidate/tasks.json')
    actions=copy.deepcopy(read(rev3/'config/assembly_rev3_candidate/actions.json')['actions'])
    p=demo/'working_stations/replay/Project/integrated_repair/data'
    screws=read(p/'External_Screw_Inventory.json')
    cache=read(demo/'data/trajectory_cache.json') if (demo/'data/trajectory_cache.json').exists() else {'actions':{}}
    evidence_path=demo/'data/animation_readiness.json'
    evidence=read(evidence_path) if evidence_path.exists() else {}
    animation_ready=(evidence.get('status')=='ANIMATION_READY' and evidence.get('reset_passed') is True
                     and evidence.get('trajectory_hash')==cache.get('trajectory_hash')
                     and bool(cache.get('trajectory_hash'))
                     and evidence.get('screws_completed')==32 and evidence.get('clamps_completed')==4
                     and evidence.get('placements_completed')==9 and evidence.get('inventory_remaining')==0)
    tasks=[]
    for t in graph['tasks']:
        tasks.append({'task_id':t['task_id'],'kind':t['kind'],'predecessors':t['predecessors'],
                      'physical_gates_preserved_in':'assembly_v1 and ra3_rev3',
                      'demo_internal_clamps':t.get('internal_existing_NEZI_clamp_points',0)})
    lanes={'BASE':'A','M1':'B','M2':'A','M3':'B','M4':'A','M5':'B','M6':'B','M7':'A','M8':'B'}
    supplies={'A':('Conveyor_A_Infeed',130),'B':('Conveyor_B_Infeed',170),'H3':('Screw_Infeed_H3_Index',27),'H4':('Screw_Infeed_H4_Index',27),'H5':('Screw_Infeed_H5_Index',27)}
    params=parameters(root)
    duration_rows=[]
    for a in actions:
        name=a['name'];kind=a['kind'];a['gates']=[];a['start_state_requirements']={};a['after_actions']=[]
        a['verification_status']='MODEL_ONLY';a['program_or_callable']='src.demo.playback:'+name
        a['path_evidence']={'scenario':'assembly_demo_v1','animation_status':'MODEL_ONLY','physical_validation':'NOT_VALIDATED'}
        a['inventory_consumption']={};a['screws']=[]
        a['preconditions']=['Task predecessors completed','Exclusive resource lease','Inventory available']
        a['postconditions']=['Recorded model completion event for '+name]
        a['end_state']={'position':'HOME'}
        if kind=='placement':
            lane=lanes[name];a['reserved_resources']=[a['robot_id'],'Central_Assembly_Zone','Fixture','SUPPLY_'+lane]
            a['start_state_requirements']['materials']=['SUPPLY_'+lane]
            # Conservative documented transfer budget when no complete trajectory
            # exists. This is an estimate, never an executable path claim.
            sec=35.+(int(name[1:]) if name!='BASE' else 0)*.5
            source='SIMULATION_ASSUMED: pick/lift/transfer/place/retract budget, 60% reference speeds'
        elif kind=='fastening':
            proc=name.split('_')[0];rows=[s for s in screws if s['task_id']==proc]
            a['screws']=[s['rdk_name'] for s in rows]
            lane='H'+str(int(rows[0]['hex_bit_mm']));a['inventory_consumption']={lane:len(rows)}
            a['end_state']['tool_mode']=lane
            a['reserved_resources']=['RA3','Central_Assembly_Zone','Fixture','SUPPLY_'+lane]
            a['start_state_requirements']['materials']=['SUPPLY_'+lane]
            clamps=2 if proc in ['M3','M6'] else 0
            a['internal_clamps']=[proc+'_H2P5_'+str(i+1) for i in range(clamps)]
            a['postconditions'] += ['Existing H2.5 clamp operation '+s for s in a['internal_clamps']]
            sec=len(rows)*24.0+clamps*5.0
            source='SIMULATION_ASSUMED: 24s pick/transfer/illustrative insertion/retract per screw; 5s per existing H2.5 clamp'
        elif kind=='supply':
            lane=name.removeprefix('SUPPLY_');axis,dist=supplies[lane]
            a['reserved_resources']=[name];a['conveyor_id']=axis;a['end_state']={'materials_ready':[name],'position_mm':dist}
            a['end_state']['position_mm']=0
            sec=params['supply_readiness_s']
            source='SIMULATION_ASSUMED: independent feeder enable/presence-readiness preparation; every actual index is timed inside its placement/fastening macro, never counted twice'
        elif kind=='output_load':
            a['reserved_resources']=['RA2','Central_Assembly_Zone','Fixture','Conveyor_Output'];sec=30.
            source='SIMULATION_ASSUMED: complete product grip/lift/transfer/release/retract budget'
        elif kind=='output_convey':
            a['reserved_resources']=['Conveyor_Output'];a['after_actions']=[20];a['conveyor_id']='Conveyor_Output';a['end_state']={'position_mm':830}
            sec=max(1.875*830/100,math.sqrt(5.774*830/300));source='MODEL_ESTIMATED: 830mm output conveyor quintic profile'
        else:
            a['reserved_resources']=[];sec=.001;source='Event advance only: no extra process duration added'
        if name in cache['actions']:
            sec=cache['actions'][name]['duration_s'];source='MODEL_ESTIMATED: sum of time-parameterized cached path and explicit tool events'
            a['path_evidence']['animation_status']=cache['actions'][name]['status']
            for op in cache['actions'][name]['ops']:
                if op['kind']=='tool':a['end_state']['tool_mode']=op['mode']
                if op['kind']=='axis' and kind!='output_convey':
                    a['end_state'].setdefault('conveyor_positions',{})[op['axis']]=op['qs'][-1][0]
                    busy=a['end_state'].setdefault('internal_conveyor_active_s',{})
                    busy[op['axis']]=busy.get(op['axis'],0.)+op['duration_s']
        if animation_ready and kind!='wait':
            a['verification_status']='DEMO_EXECUTABLE'
            a['path_evidence'].update(animation_status='DEMO_EXECUTED',result_folder=evidence['result_folder'],trajectory_hash=cache['trajectory_hash'])
        if name=='M6_FASTEN':
            a['path_evidence']['internal_clamp_limitation']='M6_H2P5_2 uses FIXTURE_TIP_ONLY_SIMULATION; RA3 access NOT_VERIFIED_OBSTRUCTED; body/drive omitted'
        a['duration_source']=source
        a['duration_model']={'duration_s':sec,'status':'MODEL_ESTIMATED','basis':source,'uncertainty':'Teaching model; no measured production calibration','measurement_scope':name+' macro from prior HOME/presented material to end state; internal rotation and feed overlap'}
        a['priority']={15:0,16:1,18:2,19:3,17:4}.get(a['action_id'],10+a['action_id'])
        duration_rows.append({'action_id':a['action_id'],'action':name,'modeled_duration_s':sec,'duration_source':source,'evidence_level':'ASSEMBLY_DEMO / MODEL_ESTIMATED','physical_duration_s':None})
    inventory={lane:sum(int(x['hex_bit_mm'])==h for x in screws) for lane,h in [('H3',3),('H4',4),('H5',5)]}
    scenario={'scenario_id':'assembly_demo_v1','version':'1.0.0','evidence_level':'MODEL_ESTIMATED','evidence_label':'ASSEMBLY_DEMO / MODEL_ESTIMATED',
        'scope':'One product: 9 placements, 32 illustrative external screws, 4 existing H2.5 clamps, loaded output',
        'MODEL_READY':True,'ANIMATION_READY':animation_ready,'PHYSICAL_VALIDATION_STATUS':'NOT_VALIDATED','blockers':[],
        'robots':['RA1','RA2','RA3'],'initial_inventory':inventory,'initial_tool_modes':{'RA1':'GRIPPER','RA2':'GRIPPER','RA3':'H3'},
        'initial_conveyors':{v[0]:0 for v in supplies.values()}|{'Conveyor_Output':0},'conveyors':[v[0] for v in supplies.values()]+['Conveyor_Output'],
        'initial_material_ready':{'SUPPLY_'+k:False for k in supplies},'required_tasks':[t['task_id'] for t in tasks],
        'required_action_ids':[a['action_id'] for a in actions if a['kind']!='wait'],
        'required_placements':list(lanes),'required_screws':[s['rdk_name'] for s in screws],
        'required_internal_clamps':['M3_H2P5_1','M3_H2P5_2','M6_H2P5_1','M6_H2P5_2'],
        'position_classes':['HOME','WORK','OUTPUT'],'tool_classes':['NONE','GRIPPER','H3','H4','H5','H2.5'],
        'max_steps':128,'max_process_time_s':10000,'resources':sorted({r for a in actions for r in a['reserved_resources']}),
        'tasks':tasks,'actions':actions,'reward':{'T_ref':1000.,'failure_penalty':100.,'success_bonus':10.},
        'parameters':params,'parallelism':'Independent first presentation may overlap. Central assembly exclusive. Subsequent indexing included inside related macro.',
        'checkpoint_policy':'New scene/hash only. Old six/23-action checkpoints rejected.',
        'physical_gates_policy':'Simplified conceptual actions in demo only; old strict scene unchanged'}
    target=root/'config/assembly_demo_v1.yaml';target.write_text(yaml.safe_dump(scenario,allow_unicode=True,sort_keys=False),encoding='utf-8')
    from .common import csv_write,save
    csv_write(demo/'data/duration_model.csv',duration_rows)
    save(demo/'data/model_readiness.json',{'MODEL_READY':True,'ANIMATION_READY':animation_ready,'PHYSICAL_VALIDATION_STATUS':'NOT_VALIDATED','external_screws':len(screws),'inventory':inventory,'internal_clamps':4,'actions':len(actions),'tasks':len(tasks)})
    return scenario

if __name__=='__main__':
    build(Path(__file__).resolve().parents[2])
