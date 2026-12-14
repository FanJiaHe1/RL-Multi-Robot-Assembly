from pathlib import Path
import copy
import pytest
from src.envs.assembly_env import AssemblyEnv,load_scenario
from src.training.evaluate import rollout
from src.core.task_graph import ReadinessError
from src.training.checkpointing import validate_hashes

ROOT=Path(__file__).resolve().parents[1]

def test_full_product_and_reset():
    env=AssemblyEnv('assembly_demo_v1',root=ROOT)
    first=env.state.fingerprint()
    result=rollout(env,'baseline_fixed')
    assert result['success'] and result['tasks_completed']==23
    assert len(env.state.completed_screws)==32
    assert len(env.state.completed_placements)==9
    assert len(env.state.completed_internal_clamps)==4
    assert env.state.inventory=={'H3':0,'H4':0,'H5':0}
    assert env.state.tool_modes['RA3']=='H4'
    assert {k:env.state.conveyor_positions['Screw_Infeed_'+k+'_Index'] for k in ['H3','H4','H5']}=={'H3':181.,'H4':489.,'H5':49.}
    env.state.completed_internal_clamps.remove('M3_H2P5_1')
    assert not env.state.product_complete(env.scenario)
    env.reset();assert env.state.fingerprint()==first
    assert rollout(env,'baseline_ready_priority')['success']

def test_independent_feed_and_central_exclusion():
    env=AssemblyEnv('assembly_demo_v1',root=ROOT);env.reset()
    for aid in [15,16,17,18,19]:
        assert env.action_masks()[aid];env.step(aid)
    assert len(env.state.events)==5 and env.state.time==0
    assert 'Central_Assembly_Zone' not in env.state.resource_owners
    assert env.action_masks()[22]
    for action in env.actions:
        if action['kind'] in ['placement','fastening','output_load']:
            assert 'Central_Assembly_Zone' in action['reserved_resources']

def test_scope_and_checkpoint_separation():
    with pytest.raises(ReadinessError):AssemblyEnv('assembly_v1',root=ROOT)
    scenario=load_scenario('assembly_demo_v1',ROOT)
    scenario['scenario_id']='assembly_v1'
    with pytest.raises(ReadinessError):AssemblyEnv(scenario,root=ROOT)
    with pytest.raises(ValueError,match='CHECKPOINT_VERSION_MISMATCH'):
        validate_hashes({'schema_hash':'old-six-actions'},{'schema_hash':AssemblyEnv('assembly_demo_v1',root=ROOT).schema_hash})

def test_missing_duration_and_inventory_rejected():
    scenario=load_scenario('assembly_demo_v1',ROOT)
    scenario['actions'][9]['duration_model']['duration_s']=None
    with pytest.raises(ReadinessError):AssemblyEnv(scenario,root=ROOT)
    env=AssemblyEnv('assembly_demo_v1',root=ROOT);env.reset();env.state.inventory['H4']=1
    assert 'inventory_missing' in env.gate.reasons(env.actions[9],env.state)

def test_playback_speed_acceleration_and_continuity():
    import numpy as np
    from src.demo.trajectory import timed_path,interpolate_samples
    qs=np.column_stack([np.linspace(0,60,41),20*np.sin(np.linspace(0,np.pi/2,41)),np.linspace(-30,-50,41),np.zeros((41,3))])
    duration=timed_path(qs);times=np.linspace(0,duration,4001)
    trajectory=np.array([interpolate_samples(qs,float(t/duration)) for t in times])
    velocity=np.gradient(trajectory,times,axis=0);acceleration=np.gradient(velocity,times,axis=0)
    assert np.max(abs(velocity))<=60.1 and np.max(abs(acceleration))<=180.5
    assert np.allclose(trajectory[0],qs[0]) and np.allclose(trajectory[-1],qs[-1])
