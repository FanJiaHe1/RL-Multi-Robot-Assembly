"""Read-only consistency checks between model categories and a captured reset.

Mapped categories describe simulator state only. They are not grip, axial-lock,
safe-home, dynamic-path, or physical-process approval signals.
"""
import math


def build_initial_mapping(snapshot, source_sha256):
    objects = {o['name']: o for o in snapshot['objects']}
    parameters = snapshot['station_parameters']
    mode_map = {'MODE_H3': 'H3', 'MODE_H4': 'H4', 'MODE_H5': 'H5'}
    bit = mode_map[parameters['Bit_Mode_State']]
    return {
        'source_file': 'data/reset_initial_fingerprint.json', 'source_sha256': source_sha256,
        'scene_sha256': snapshot['scene_sha256'],
        'scope': 'INITIAL_SCENE_ONLY; captured simulator categories, not physical grip/lock or safe-home approval',
        'tool_mapping': {
            'RA1': {'class': 'GRIPPER', 'evidence_object': 'RA1_RobotiQ_2F85_Mechanism',
                    'simulated_jaw_mm': objects['RA1_RobotiQ_2F85_Mechanism']['joints'][0], 'physical_grip_verified': False},
            'RA2': {'class': 'GRIPPER', 'evidence_object': 'RA2_ActualCAD_Gripping_TCP_CANDIDATE',
                    'simulated_extension_mm': parameters['RA2_GRIPPER_EXTENSION_MM'], 'physical_grip_verified': False},
            'RA3': {'class': bit, 'station_parameter': 'Bit_Mode_State', 'station_value': parameters['Bit_Mode_State'],
                    'logical_value': snapshot['logical_state']['tool_modes']['RA3'],
                    'BIT_MODE_READY': parameters['BIT_MODE_READY'], 'AXIAL_LOCK_SIMULATED': parameters['AXIAL_LOCK_SIMULATED'],
                    'physical_lock_verified': False}},
        'robot_position_classes': {
            robot: {'class': 'HOME', 'object_name': name, 'snapshot_joints_deg': objects[name]['joints'],
                    'meaning': 'Captured baseline pose only; shared-zone occupancy and motion eligibility remain separately gated'}
            for robot, name in [('RA1', 'RA1_PiPER'), ('RA2', 'RA2_FR5'), ('RA3', 'RA3_PiPER')]},
        'inventory_source': 'logical_state.inventory individual screw identities; H3/H4/H5 = 4/20/2',
        'conveyor_source': 'Each named one-axis object joints[0], all six axes at 0 mm',
        'material_ready_source': 'station_parameters.SUPPLY_READY = 0, BASE is not ready at pick',
        'initial_progress_source': 'logical_state has empty events/reservations/placed/fastened; ASSEMBLY_COMPLETE and PRODUCT_FINISHED are 0',
        'limitations': ['BIT_MODE_READY and AXIAL_LOCK_SIMULATED are simulator flags, not physical lock verification',
                       'HOME identifies captured joints, not an independently verified shared-zone-safe waiting pose',
                       'Stored ERROR_REASON is legacy diagnostic text while ERROR=0; unresolved engineering gates remain blocked']}


def validate_initial_mapping(scenario, snapshot, atol=1e-5):
    issues = []
    objects = {o['name']: o for o in snapshot['objects']}
    parameters = snapshot['station_parameters']
    logical = snapshot['logical_state']
    mode_map = {'MODE_H3': 'H3', 'MODE_H4': 'H4', 'MODE_H5': 'H5'}
    bit_mode = parameters.get('Bit_Mode_State')
    if bit_mode not in mode_map:
        issues.append('Unknown simulated Bit_Mode_State')
    elif scenario['initial_tool_modes'].get('RA3') != mode_map[bit_mode]:
        issues.append('RA3 tool category differs from captured Bit_Mode_State')
    if logical.get('tool_modes', {}).get('RA3') != f'{bit_mode}_SIMULATED':
        issues.append('Captured logical and station RA3 tool modes disagree')
    for robot, marker in [('RA1', 'RA1_RobotiQ_2F85_Mechanism'),
                          ('RA2', 'RA2_ActualCAD_Gripping_TCP_CANDIDATE')]:
        if scenario['initial_tool_modes'].get(robot) != 'GRIPPER' or marker not in objects:
            issues.append(f'{robot} gripper category/object mapping mismatch')
    inventory = {k: len(v) for k, v in logical.get('inventory', {}).items()}
    if scenario['initial_inventory'] != inventory:
        issues.append('Inventory counts differ from reset screw identities')
    expected_screws = {s for values in logical.get('inventory', {}).values() for s in values}
    if expected_screws != set(scenario['required_screws']):
        issues.append('Required screw identity set differs from captured inventory')
    for name, position in scenario['initial_conveyors'].items():
        joints = objects.get(name, {}).get('joints', [])
        if len(joints) != 1 or not math.isclose(position, joints[0], abs_tol=atol, rel_tol=0.0):
            issues.append(f'{name} initial axis differs from reset')
    if scenario['initial_material_ready'].get('BASE') != bool(parameters.get('SUPPLY_READY')):
        issues.append('BASE readiness differs from SUPPLY_READY')
    mapping = scenario.get('initial_state_mapping', {})
    for robot, entry in mapping.get('robot_position_classes', {}).items():
        joints = objects.get(entry['object_name'], {}).get('joints', [])
        expected = entry['snapshot_joints_deg']
        if entry['class'] != 'HOME' or len(joints) != len(expected) or any(
                not math.isclose(a, b, abs_tol=atol, rel_tol=0.0) for a, b in zip(joints, expected)):
            issues.append(f'{robot} HOME category does not bind to captured baseline joints')
    if logical.get('events') or logical.get('reservations') or logical.get('placed') or logical.get('fastened'):
        issues.append('Captured initial logical state contains progress or active reservations')
    if logical.get('product_complete') or parameters.get('ASSEMBLY_COMPLETE') or parameters.get('PRODUCT_FINISHED'):
        issues.append('Captured initial station claims product completion')
    return issues
