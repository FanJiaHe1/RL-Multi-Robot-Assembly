"""Guard tests for the offline Rev2 adapter; these do not certify robot paths."""
import importlib.util
from pathlib import Path
import pytest

ROOT=Path(__file__).resolve().parents[1]
FILE=ROOT/'working_stations/replay/Project/integrated_repair/scripts/rl_screw_fastening.py'
spec=importlib.util.spec_from_file_location('ra3_fastening_test_module',FILE)
adapter=importlib.util.module_from_spec(spec);spec.loader.exec_module(adapter)

@pytest.fixture
def config():return adapter.read(FILE.parents[1]/'data/screw_fastening_config.json')

def test_missing_engagement_never_uses_full_screw_length(config):
    config['simulation_only_engagement_override_mm']={}
    with pytest.raises(ValueError):
        adapter.resolve_parameters(config,{'nominal_pitch_mm':.8,'length_mm':40,'task_id':'M1'})

def test_demo_and_cad_engagement_have_distinct_evidence(config):
    demo=adapter.resolve_parameters(config,{'nominal_pitch_mm':.8,'length_mm':25,'task_id':'M1'})
    actual=adapter.resolve_parameters(config,{'nominal_pitch_mm':.8,'length_mm':40,'thread_engagement_mm':9.8,'task_id':'M6'})
    assert demo['screw_turns']==2 and demo['insertion_depth']==1.6
    assert 'DEMONSTRATION' in demo['insertion_depth_source']
    assert actual['screw_turns']==pytest.approx(12.25)
    assert actual['insertion_depth_source'].startswith('REV2_LOCAL_CAD')
    assert not actual['physical_tightening_direction_correct']

@pytest.mark.parametrize('size',[2,2.5,3.5,6,None])
def test_unsupported_hex_never_truncates_or_reuses_h3(size):
    with pytest.raises(adapter.DispatchRejected):adapter.supported_tool_mode(size)

@pytest.mark.parametrize('turns,depth,pitch',[(3,1.6,.8),(float('nan'),1.6,.8),(2,-1,.8),(2,1.6,0)])
def test_inconsistent_or_nonfinite_thread_parameters_rejected(config,turns,depth,pitch):
    config.update(screw_turns=turns,insertion_depth=depth,screw_pitch=pitch)
    with pytest.raises(ValueError):adapter.resolve_parameters(config,{'task_id':'M1'})

def test_rev2_external_screws_and_preassembled_clamps_not_double_counted():
    rows,audit=adapter.build_catalog()
    assert len({r['screw_id'] for r in rows})==32
    assert {t:sum(r['task_id']==t for r in rows) for t in ('M1','M2','M3','M4','M5','M6','M7','M8')}==dict(zip(('M1','M2','M3','M4','M5','M6','M7','M8'),(2,2,2,4,4,2,8,8)))
    assert audit['in_place_NEZI_clamps']==4 and audit['preassembled_ISO']==20
    assert all(r['production_status']=='BLOCKED' for r in rows)

def test_narrow_user_waiver_does_not_authorize_other_gates(config):
    waiver=config['user_authorized_internal_fit_waiver']
    assert waiver['gate']=='M5_INTERNAL_FK10_WORM_FIT_GATE'
    assert 'BASE_FIXTURE_CONTACT' in config['preserve_gates']
    assert 'M6_INTERFACE_GATE' in config['preserve_gates']
    assert not config['production_registry_promotion']

def test_batch_requires_live_complete_single_evidence():
    controller=adapter.ScrewFastener.__new__(adapter.ScrewFastener);controller.rows=[]
    with pytest.raises(adapter.DispatchRejected):controller.fasten_batch('M1',{'task_id':'M1','fastening_status':'BLOCKED'})
    with pytest.raises(adapter.DispatchRejected):controller.fasten_batch('M1',{'task_id':'M1','fastening_status':'SIMULATED_COMPLETE'})

def test_ik_fk_error_detects_translation_even_with_matching_axis():
    expected=[[1,0,0,1700],[0,1,0,-548],[0,0,1,863.45],[0,0,0,1]]
    actual=[r[:] for r in expected];actual[2][3]=971.78644714
    distance,rotation=adapter.pose_errors(expected,actual)
    assert distance==pytest.approx(108.33644714) and rotation==0

def test_guard_time_is_not_reported_as_robot_motion():
    row={'attempt_sim_clock_start_s':10,'attempt_sim_clock_end_s':23,'diagnostic_attempt_simulation_clock_s':13}
    adapter.attach_motion_timing([row],{'records':[]})
    assert row['RoboDK_SimulationTime'] is None and row['complete_fastening_time_s'] is None
    assert row['diagnostic_attempt_simulation_clock_s']==13

def test_partial_native_time_excludes_checks_and_failed_or_async_calls():
    row={'attempt_sim_clock_start_s':10,'attempt_sim_clock_end_s':23}
    good={'instruction':'MoveJ','item':'RA3_PiPER','status':'RETURNED','sim_start_s':11,'sim_end_s':15,'sim_clock_elapsed_s':4}
    adapter.attach_motion_timing([row],{'records':[good,dict(good,status='ERROR'),dict(good,keywords={'blocking':False})]})
    assert row['RoboDK_SimulationTime']==4 and row['complete_fastening_time_s'] is None
