"""One explicit teaching parameter set, persisted in assembly_demo_v2_900s.yaml."""
from pathlib import Path
import hashlib,json,math
import yaml

DEFAULTS=dict(reference_status='SIMULATION_ASSUMED',joint_reference_speed_deg_s=100,
    transfer_reference_speed_mm_s=300,approach_reference_speed_mm_s=50,spindle_reference_rpm=600,
    speed_override=.70,joint_acceleration_deg_s2=180,linear_acceleration_mm_s2=300,
    conveyor_speed_mm_s=100,tool_selection_s=.6,acquisition_s=.25,release_s=.25,
    illustrative_turns=2,illustrative_feed_mm=1.6,position_tolerance_mm=1.,orientation_tolerance_deg=1.,
    playback_fps=25,default_playback_multiplier=5,concept_tool_exchange_s=3.,clamp_settle_s=.5,
    supply_readiness_s=.5,positioner_lift_speed_mm_s=100,positioner_tilt_speed_deg_s=60,
    fixture_tip_clearance_retract_mm=20.,fixture_tip_park_y_distance_mm=80.,
    physical_preload_N=None,physical_torque_Nm=None,real_production_time_s=None,
    source='User-authorized teaching references; no manufacturer performance or physical validation claim')

def parameters(root=None):
    root=Path(root) if root else Path(__file__).resolve().parents[2]
    path=root/'config/assembly_demo_v2_900s.yaml';values=dict(DEFAULTS)
    if path.exists():values.update(yaml.safe_load(path.read_text(encoding='utf-8')).get('parameters',{}))
    for key in DEFAULTS:
        value=values[key]
        if isinstance(value,(int,float)) and (not math.isfinite(value) or value<=0):raise ValueError('模型参数必须是正的有限数值：'+key)
    return values

def parameter_hash(values=None):
    return hashlib.sha256(json.dumps(values or parameters(),sort_keys=True,ensure_ascii=False).encode()).hexdigest()

MODEL=parameters()
