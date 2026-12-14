"""Recompute model times from the cached tracks, never API call or idle time."""
from .trajectory import *
from .parameters import parameter_hash

def retime_cache():
    path=DEMO/'data/trajectory_cache.json';cache=read(path);rows=[]
    for name,action in cache['actions'].items():
        total=0.
        # A cached development macro may contain two successive restores of
        # the same tool. No second exchange occurs and no time is charged.
        active=False;filtered=[]
        for op in action['ops']:
            if op['kind']=='concept_tool':
                if op['tool'] is None and not active:continue
                active=op['tool'] is not None
            filtered.append(op)
        action['ops']=filtered
        for index,op in enumerate(action['ops']):
            kind=op['kind'];old=op['duration_s'];source='Configured conceptual tool/state operation'
            if kind=='motion':
                distance=op.get('linear_sample_mm',0)*(len(op['qs'])-1)
                transfer=any(text in op['label'] for text in ['平移','高位转移'])
                op['approach']=not transfer
                op['duration_s']=timed_path(op['qs'],distance,approach=not transfer)
                if op.get('spindle_turns'):
                    op['duration_s']=max(op['duration_s'],1.875*op['spindle_turns']/(MODEL['spindle_reference_rpm']*MODEL['speed_override']/60))
                source='Quintic time scaling + monotone joint interpolation; linear speed and spindle peak speed bounded; simultaneous feed/rotation uses maximum, not sum'
            elif kind=='axis':
                op['duration_s']=duration(op['qs'][-1][0]-op['qs'][0][0],MODEL['conveyor_speed_mm_s'],MODEL['linear_acceleration_mm_s2']);source='Quintic conveyor speed/acceleration bound'
            elif kind in ['fixture_index','fixture_motion']:
                mm,deg=pose_error(op['poses'][0],op['poses'][-1]);op['duration_s']=max(duration(mm,MODEL['positioner_lift_speed_mm_s'],MODEL['linear_acceleration_mm_s2']),duration(deg,MODEL['positioner_tilt_speed_deg_s'],MODEL['joint_acceleration_deg_s2']));source='SIMULATION_ASSUMED supported workholder motion'
            elif kind=='attach':op['duration_s']=MODEL['acquisition_s']
            elif kind=='release':op['duration_s']=MODEL['release_s']
            elif kind=='tool':op['duration_s']=MODEL['tool_selection_s']
            elif kind=='concept_tool':op['duration_s']=MODEL['concept_tool_exchange_s']
            elif kind=='dwell' and 'H2.5' in op['label']:op['duration_s']=MODEL['clamp_settle_s']
            if op['duration_s']<=0:raise ValueError('Non-positive macro operation time')
            rows.append({'action':name,'step':index,'kind':kind,'operation':op.get('label'),'model_start_s':total,'modeled_duration_s':op['duration_s'],'source':source,'real_process_time_s':None})
            total+=op['duration_s']
        action['duration_s']=total
    cache['parameter_hash']=parameter_hash();cache['timing_model']='Quintic and monotone Hermite v1, bounded peak speed and acceleration'
    cache.setdefault('geometry_code_hashes',geometry_code_hashes())
    cache['status']='ALL_MACROS_PRECOMPUTED' if len(cache['actions'])==19 and len(cache['screws'])==32 else 'PARTIAL_PRECOMPUTED'
    cache['trajectory_hash']=hashlib.sha256(json.dumps(cache['actions'],sort_keys=True).encode()).hexdigest()
    save(path,cache);csv_write(DEMO/'data/macro_operation_times.csv',rows)
    return cache

if __name__=='__main__':retime_cache()
