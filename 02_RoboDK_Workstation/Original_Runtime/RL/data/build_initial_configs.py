"""One-time provenance-preserving configuration derivation (source is read-only)."""
from pathlib import Path
import csv
import json
import statistics
import hashlib
import sys

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT.parent / 'SB_IAR_ScrewFeed'
PREP = SOURCE / 'rl_preparation'
sys.path.insert(0, str(ROOT))
from src.core.state_mapping import build_initial_mapping


def write(path, data):
    path = ROOT / path
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')


def action(aid, task, duration=None, kind='placement', resources=None, robot=None, status='MODEL_ONLY'):
    return {'action_id': aid, 'name': task, 'task_id': task, 'robot_id': robot,
            'tool_id': None, 'program_or_callable': 'EventSimulationBackend.dispatch',
            'preconditions': ['DAG predecessors have completion evidence', 'resources free'],
            'postconditions': ['event ended', 'resource leases released', 'unique completion evidence'],
            'reserved_resources': resources or [], 'start_state_requirements': {},
            'end_state': {'position': 'HOME'},
            'duration_source': 'tests/fixtures/software_test.yaml: hand-defined deterministic test problem',
            'duration_model': {'duration_s': duration, 'status': 'SOFTWARE_TEST',
                               'measurement_scope': 'Complete synthetic macro from HOME to HOME',
                               'uncertainty': 'not an engineering measurement', 'basis': 'hand-calculable scheduling fixture'},
            'path_evidence': {}, 'verification_status': status, 'kind': kind,
            'priority': aid, 'screws': [], 'inventory_consumption': {}}


def main():
    graph = json.loads((PREP / 'models/Assembly_Task_Graph.json').read_text(encoding='utf-8-sig'))
    tasks, actions = [], []
    for t in graph['tasks']:
        tid = t['id']
        category = 'gate' if 'GATE' in tid else ('fastening' if 'FASTEN' in tid else ('output' if tid == 'OUTPUT' else 'placement'))
        tasks.append({'task_id': tid, 'predecessors': t['predecessors'], 'kind': category,
                      'source': 'rl_preparation/models/Assembly_Task_Graph.json',
                      'completion_condition': t['completion_condition'], 'screws': t['screws'],
                      'gate_state': 'UNRESOLVED' if category == 'gate' else None})
    byid = {t['id']: t for t in graph['tasks']}
    order = ['BASE'] + [f'M{i}' for i in range(1, 9)] + [f'M{i}_FASTEN' for i in (1, 2, 3, 4, 7, 8)]
    for tid in order:
        t = byid[tid]
        robot = 'RA' + t['robot'][2]
        kind = 'fastening' if 'FASTEN' in tid else 'placement'
        a = action(len(actions), tid, kind=kind, robot=robot,
                   resources=[robot, 'Central_Assembly_Zone', 'Fixture', 'WorkcellMotion'],
                   status='IMPLEMENTED_NOT_VERIFIED' if tid == 'BASE' else 'NOT_IMPLEMENTED')
        a.update(tool_id=t['tool'], program_or_callable=t['program'] if t['program'] != 'NA' else None,
                 screws=t['screws'], duration_source='data/operation_durations.csv',
                 duration_model={'duration_s': None, 'status': 'MISSING',
                                 'measurement_scope': f'Complete {tid} macro including pick/tool/retreat and state transition',
                                 'uncertainty': 'not measured'},
                 path_evidence={'status': 'NO_VALIDATED_COMPLETE_ACTION', 'legacy_evidence': t['verification'],
                                'required_bindings': ['start_pose', 'TCP', 'payload', 'scene_hash', 'other_robot_wait_poses', 'collision_config_hash']})
        if kind == 'fastening':
            a['inventory_consumption'] = {t['tool'][0]: len(t['screws'])}
        a['gates'] = [x for x in t['predecessors'] if 'GATE' in x]
        actions.append(a)
    for name in ['SUPPLY_A', 'SUPPLY_B', 'SUPPLY_H3', 'SUPPLY_H4', 'SUPPLY_H5']:
        tasks.append({'task_id': name, 'predecessors': [], 'kind': 'supply',
                      'completion_condition': 'Requested next required material is ready with verified index/stock transition',
                      'source': 'RL_Action_Space_Proposal.md; repeated index request semantics not yet calibrated'})
        a = action(len(actions), name, kind='supply', resources=[name, 'WorkcellMotion'], status='IMPLEMENTED_NOT_VERIFIED')
        a.update(duration_source='data/operation_durations.csv', program_or_callable=None,
                 duration_model={'duration_s': None, 'status': 'MISSING',
                                 'measurement_scope': 'Request-dependent next feed position, including stock handoff',
                                 'uncertainty': 'first index evidence does not calibrate arbitrary subsequent requests'},
                 path_evidence={'status': 'FIRST_INDEX_OR_QUEUE_GEOMETRY_ONLY'})
        actions.append(a)
    for name, kind, robot in [('OUTPUT_LOAD', 'output_load', 'RA2'), ('OUTPUT_CONVEY', 'output_convey', None)]:
        a = action(len(actions), 'OUTPUT', kind=kind, robot=robot,
                   resources=([robot] if robot else []) + ['Conveyor_Output', 'WorkcellMotion'],
                   status='IMPLEMENTED_NOT_VERIFIED')
        a.update(name=name, duration_source='data/operation_durations.csv',
                 duration_model={'duration_s': None, 'status': 'MISSING',
                                 'measurement_scope': 'From valid fully assembled product state; fixture-to-carrier' if robot else 'Loaded carrier after OUTPUT_LOAD to exit 830 mm',
                                 'uncertainty': 'no full assembly precondition or calibrated complete macro'},
                 program_or_callable='validate_finished_with_screws_transfer.py' if robot else 'check_loaded_outfeed.py',
                 path_evidence={'status': 'PREASSEMBLED_GEOMETRY_ONLY'},
                 gates=['M5_INTERFACE_GATE', 'M6_INTERFACE_GATE'])
        if not robot:
            a['after_actions'] = [20]
        actions.append(a)
    wait = action(22, 'WAIT', kind='wait', status='MODEL_ONLY')
    wait['duration_source'] = 'Next existing completion event; no independent duration'
    wait['duration_model'] = {'duration_s': None, 'status': 'EVENT_ADVANCE', 'measurement_scope': 'advance to existing event'}
    actions.append(wait)
    required = [t['task_id'] for t in tasks if t['kind'] not in {'gate', 'supply'}]
    screws = [s for t in tasks for s in t.get('screws', [])]
    scenario = {'scenario_id': 'assembly_v1', 'version': '1.0.0', 'data_version': 'screwfeed-audit-20261115',
                'evidence_level': 'PROVISIONAL_MODEL', 'scope': 'BLOCKED full three-robot assembly from stocked loose parts through 26 screws and final exit',
                'blockers': ['M5_INTERFACE_GATE unresolved', 'M6_INTERFACE_GATE unresolved',
                             'RA3 screw acquisition/fastening lacks executable verified macros',
                             'Full-action duration and transition boundaries missing',
                             'No verified independent-feed concurrency; WorkcellMotion globally serial',
                             'Source graph fastening gates are conservative assumptions pending process confirmation'],
                'robots': ['RA1', 'RA2', 'RA3'], 'robot_models': {'RA1': 'AgileX PiPER', 'RA2': 'FAIRINO FR5', 'RA3': 'AgileX PiPER'},
                'initial_inventory': {'H3': 4, 'H4': 20, 'H5': 2},
                'initial_tool_modes': {'RA1': 'GRIPPER', 'RA2': 'GRIPPER', 'RA3': 'H3'},
                'initial_conveyors': {x: 0.0 for x in ['Conveyor_A_Infeed', 'Conveyor_B_Infeed', 'Screw_Infeed_H3_Index', 'Screw_Infeed_H4_Index', 'Screw_Infeed_H5_Index', 'Conveyor_Output']},
                'conveyors': ['Conveyor_A_Infeed', 'Conveyor_B_Infeed', 'Screw_Infeed_H3_Index', 'Screw_Infeed_H4_Index', 'Screw_Infeed_H5_Index', 'Conveyor_Output'],
                'initial_material_ready': {'BASE': False}, 'max_steps': 256,
                'required_tasks': required, 'required_action_ids': list(range(15)) + [20, 21],
                'required_placements': ['BASE'] + [f'M{i}' for i in range(1, 9)], 'required_screws': screws,
                'completion_scope': 'One OUTPUT parent completes only after action 20 and 21; no parent duration is added',
                'time_boundary': 'Before first necessary material preparation to required 26 screws completed and loaded product exit',
                'position_classes': ['HOME', 'WORK', 'OUTPUT'], 'tool_classes': ['NONE', 'GRIPPER', 'H3', 'H4', 'H5']}
    write('config/tasks.yaml', {'version': '1.0.0', 'tasks': tasks})
    write('config/actions.yaml', {'version': '1.0.0', 'actions': actions})
    write('config/resources.yaml', {'resources': sorted({r for a in actions for r in a['reserved_resources']}),
                                    'concurrency_evidence': 'No shared-zone or feed overlap verified; WorkcellMotion serial until explicit new evidence'})
    reset_snapshot = ROOT / 'data/reset_initial_fingerprint.json'
    if reset_snapshot.exists():
        captured = json.loads(reset_snapshot.read_text(encoding='utf-8'))
        mapping = build_initial_mapping(captured, hashlib.sha256(reset_snapshot.read_bytes()).hexdigest())
        scenario['initial_state_mapping'] = mapping
        scenario['initial_tool_modes']['RA3'] = mapping['tool_mapping']['RA3']['class']
    write('config/environment.yaml', scenario)
    write('config/reward.yaml', {'T_ref': 300.0, 'scale_source': 'explicit software scale only, full baseline unavailable',
                                'success_bonus': 2.0, 'failure_penalty': 100.0, 'gamma': 1.0})
    fixture_tasks = [{'task_id': 'A', 'predecessors': [], 'kind': 'placement'},
                     {'task_id': 'B', 'predecessors': [], 'kind': 'placement'},
                     {'task_id': 'C', 'predecessors': ['B'], 'kind': 'placement'},
                     {'task_id': 'D', 'predecessors': ['A'], 'kind': 'fastening'},
                     {'task_id': 'E', 'predecessors': ['C', 'D'], 'kind': 'output'}]
    fixture_actions = []
    for tid, duration, robot, kind in [('A', 2.0, 'TEST_R1', 'placement'), ('B', 5.0, 'TEST_R1', 'placement'),
                                       ('C', 8.0, 'TEST_R2', 'placement'), ('D', 3.0, 'TEST_R3', 'fastening'),
                                       ('E', 1.0, 'TEST_R2', 'output')]:
        a = action(len(fixture_actions), tid, duration, kind, [robot], robot)
        a['start_state_requirements'] = {'position': 'HOME'}
        if tid == 'D':
            a['screws'] = ['TEST_S1', 'TEST_S2']
            a['inventory_consumption'] = {'TEST_H4': 2}
        a['priority'] = {'B': 0, 'C': 1, 'A': 2, 'D': 3, 'E': 4}[tid]
        fixture_actions.append(a)
    fixture_actions.append(action(5, 'WAIT', kind='wait'))
    fixture = {'scenario_id': 'software_test', 'version': 'software-scheduling-v1', 'evidence_level': 'SOFTWARE_TEST',
               'scope': 'Synthetic two-order resource scheduling test; no correspondence to assembly production performance',
               'tasks': fixture_tasks, 'actions': fixture_actions, 'blockers': [],
               'resources': ['TEST_R1', 'TEST_R2', 'TEST_R3'], 'robots': ['TEST_R1', 'TEST_R2', 'TEST_R3'],
               'initial_inventory': {'TEST_H4': 2}, 'initial_tool_modes': {}, 'initial_conveyors': {},
               'initial_material_ready': {}, 'max_steps': 64, 'required_tasks': ['A', 'B', 'C', 'D', 'E'],
               'required_action_ids': [0, 1, 2, 3, 4], 'required_placements': ['A', 'B', 'C'],
               'required_screws': ['TEST_S1', 'TEST_S2'], 'conveyors': [],
               'reward': {'T_ref': 16.0, 'success_bonus': 2.0, 'failure_penalty': 10.0, 'gamma': 1.0},
               'time_boundary': 'First synthetic macro at logical 0 to completion of E',
               'hand_calculation': {'fixed_A_first_s': 16.0, 'B_first_s': 14.0},
               'transition_time': 'All synthetic macros explicitly include return to HOME; no omitted inter-task travel',
               'position_classes': ['HOME', 'WORK', 'OUTPUT'], 'tool_classes': ['NONE', 'GRIPPER', 'H3', 'H4', 'H5']}
    write('tests/fixtures/software_test.yaml', fixture)
    rows = []
    for a in actions:
        if a['kind'] == 'wait':
            continue
        rows.append({'task_id': a['name'], 'motion_time_s': 'NA', 'tool_time_s': 'NA', 'process_wait_s': 'NA',
                     'duration_s': 'NA', 'source_type': 'MISSING_COMPLETE_MACRO', 'source_file': str(PREP / 'raw_data/Operation_Times.csv'),
                     'measurement_scope': a['duration_model']['measurement_scope'],
                     'uncertainty': a['duration_model']['uncertainty'], 'status': 'BLOCKED'})
    raw = list(csv.DictReader((PREP / 'raw_data/Operation_Times.csv').open(encoding='utf-8-sig')))
    for operation in ['BASE', 'OUTPUT']:
        selected = [r for r in raw if r['operation'] == operation]
        runids = sorted({r['run_id'] for r in selected})
        for col, scope in [('estimate_s', 'sum of RA2 segmented motion estimates, excludes tool process and other mechanisms'),
                           ('sim_clock_s', 'sum of observed blocking Move simulation clock deltas incl API latency; BASE includes A infeed')]:
            sums = [sum(float(r[col]) for r in selected if r['run_id'] == run and r[col] != 'NA') for run in runids]
            rows.append({'task_id': operation, 'motion_time_s': statistics.median(sums), 'tool_time_s': 'NA',
                         'process_wait_s': 'NA', 'duration_s': 'NA',
                         'source_type': 'PARTIAL_MOTION_ESTIMATE' if col == 'estimate_s' else 'PARTIAL_MOVE_SIM_CLOCK',
                         'source_file': str(PREP / 'raw_data/Operation_Times.csv'),
                         'measurement_scope': scope, 'uncertainty': f'3 repeats, range {min(sums):.12g}..{max(sums):.12g}; not full macro time',
                         'status': 'REFERENCE_ONLY_NOT_SELECTED_FOR_MODEL'})
    for r in raw:
        if r['operation'] in {'FIRST_SCREW_INDEX', 'GEOMETRIC_CARGO_OUTFEED', 'EMPTY_OUTFEED'}:
            rows.append({'task_id': r['robot'], 'motion_time_s': r['sim_clock_s'], 'tool_time_s': 'NA',
                         'process_wait_s': 'NA', 'duration_s': 'NA', 'source_type': 'PARTIAL_MOVE_SIM_CLOCK',
                         'source_file': str(PREP / 'raw_data/Operation_Times.csv'),
                         'measurement_scope': r['operation'], 'uncertainty': 'single scoped sample, no completed macro calibration',
                         'status': 'REFERENCE_ONLY_NOT_SELECTED_FOR_MODEL'})
    with (ROOT / 'data/operation_durations.csv').open('w', encoding='utf-8-sig', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader(); writer.writerows(rows)
    with (ROOT / 'data/action_evidence.csv').open('w', encoding='utf-8-sig', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=['action_id', 'name', 'task_id', 'verification_status', 'scope', 'path_evidence'])
        writer.writeheader()
        for a in actions:
            writer.writerow({k: a[k] for k in ['action_id', 'name', 'task_id', 'verification_status']} |
                            {'scope': scenario['scope'], 'path_evidence': json.dumps(a['path_evidence'], ensure_ascii=False)})


if __name__ == '__main__':
    main()
