from pathlib import Path
import copy,json
import numpy as np
import pytest
from src.envs.assembly_env import AssemblyEnv,load_scenario
from src.training.evaluate import rollout
from src.core.task_graph import ReadinessError

ROOT=Path(__file__).resolve().parents[1]

def test_new_routes_have_real_cost_and_preserve_whole_product():
    env=AssemblyEnv('assembly_demo_v2_900s',root=ROOT)
    assert env.action_space.n==29
    times=set()
    for seed in range(16):
        result=rollout(env,'random_valid',seed)
        assert result['success'] and result['invalid_actions']==0
        assert len(env.state.completed_screws)==32 and len(env.state.completed_placements)==9
        assert len(env.state.completed_internal_clamps)==4 and sum(env.state.inventory.values())==0
        for ids in env.scenario['required_action_groups'].values():
            assert sum(i in env.state.completion_evidence for i in ids)==1
            assert sum(env.state.action_status[i]=='EXCLUDED' for i in ids)==1
        times.add(round(result['modeled_makespan_s'],6))
    assert len(times)>1
    env.reset();assert sum(env.state.inventory.values())==32
    assert all(s=='PENDING' for s in env.state.action_status.values())

def test_alternative_cannot_drop_screws_or_bypass_resources():
    scene=load_scenario('assembly_demo_v2_900s',ROOT)
    aid=next(iter(scene['required_action_groups'].values()))[-1]
    scene['actions'][aid]['screws']=scene['actions'][aid]['screws'][:-1]
    with pytest.raises(ValueError,match='postconditions'):AssemblyEnv(scene,root=ROOT)
    scene=load_scenario('assembly_demo_v2_900s',ROOT);scene['scenario_id']='assembly_v1'
    with pytest.raises(ReadinessError):AssemblyEnv(scene,root=ROOT)

def test_m1_choice_is_exclusive_immediately_and_not_only_after_finish():
    env=AssemblyEnv('assembly_demo_v2_900s',root=ROOT)
    from src.agents.rule_based import choose_action
    ids=env.scenario['required_action_groups']['M1_FASTEN_route']
    while not env.action_masks()[ids[0]]:env.step(choose_action(env))
    assert env.action_masks()[ids].all()
    stock=env.state.inventory['H4'];env.step(ids[-1])
    assert not env.action_masks()[ids].any()
    assert env.state.inventory['H4']==stock-2
    assert 'Central_Assembly_Zone' in env.state.resource_owners

def test_continuous_profile_bounds_and_real_endpoints():
    from src.demo_v2.path_profile import make_profile,joint_at,audit
    qs=np.column_stack([np.linspace(0,50,41),np.sin(np.linspace(0,np.pi/2,41))*25,np.zeros((41,4))])
    tcp=np.column_stack([np.linspace(0,350,41),np.zeros((41,2))])
    profile=make_profile(qs,tcp);check=audit(qs,tcp,profile,subdivisions=25)
    assert check['velocity_ratio']<=1.001 and check['acceleration_ratio']<=1.001
    op={'time_profile':profile,'duration_s':profile['times'][-1],'qs':qs}
    assert np.allclose(joint_at(op,0)[0],qs[0]) and np.allclose(joint_at(op,1)[0],qs[-1])
    assert np.count_nonzero(np.asarray(profile['v'])[1:-1]==0)==0

def test_frozen_changes_rejected(tmp_path):
    from src.demo_v2.frozen import verify,digest,manifest_path
    target=tmp_path/'scene.yaml';target.write_text('frozen',encoding='utf8')
    p=manifest_path(tmp_path);p.parent.mkdir(parents=True);p.write_text(json.dumps({'files':{'scene.yaml':digest(target)}}),encoding='utf8')
    assert verify(tmp_path)
    target.write_text('changed',encoding='utf8')
    with pytest.raises(RuntimeError,match='Frozen V2 changed'):verify(tmp_path)
