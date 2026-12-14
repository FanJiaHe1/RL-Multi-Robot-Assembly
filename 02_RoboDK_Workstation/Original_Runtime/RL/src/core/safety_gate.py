"""Pure legal-mask query and atomic dispatch-time recheck."""
import numpy as np


class SafetyGate:
    def __init__(self, scenario, graph, registry):
        self.scenario, self.graph, self.registry = scenario, graph, registry

    def reasons(self, action, state):
        if state.error:
            return ['fault_latched']
        if action.get('kind') == 'wait':
            return [] if state.events else ['no_future_event']
        reasons = []
        aid, tid = action['action_id'], action['task_id']
        if state.action_status.get(aid) != 'PENDING':
            reasons.append('already_started_or_completed')
        accepted = {'MODEL_ONLY', 'VERIFIED_EXECUTABLE'}
        if self.scenario.get('scenario_id') in {'assembly_demo_v1','assembly_demo_v2_900s'}:
            accepted.add('DEMO_EXECUTABLE')
        if action['verification_status'] not in accepted:
            reasons.append('action_not_ready')
        if not self.graph.prerequisites_met(tid, state):
            reasons.append('predecessor_incomplete')
        if any(prev not in state.completion_evidence for prev in action.get('after_actions', [])):
            reasons.append('previous_child_action_incomplete')
        if any(r in state.resource_owners for r in action['reserved_resources']):
            reasons.append('resource_busy')
        if action.get('gates') and not all(g in state.task_evidence for g in action['gates']):
            reasons.append('interface_gate_unresolved')
        for item, needed in action.get('inventory_consumption', {}).items():
            if state.inventory.get(item, 0) < needed:
                reasons.append('inventory_missing')
        requirements = action['start_state_requirements']
        robot = action['robot_id']
        if requirements.get('position') and state.robot_positions.get(robot) != requirements['position']:
            reasons.append('start_position_mismatch')
        if requirements.get('tool_mode') and state.tool_modes.get(robot) != requirements['tool_mode']:
            reasons.append('tool_mode_mismatch')
        if any(not state.material_ready.get(x) for x in requirements.get('materials', [])):
            reasons.append('material_not_ready')
        return reasons

    def mask(self, state):
        mask = np.zeros(len(self.registry.actions), dtype=bool)
        wait_ids = []
        for a in self.registry.actions:
            if a.get('kind') == 'wait':
                wait_ids.append(a['action_id'])
            else:
                mask[a['action_id']] = not self.reasons(a, state)
        # Wait is a necessary event advance only, never an artificial extra choice.
        if not mask.any() and state.events and not state.error:
            mask[wait_ids] = True
        return mask

    def recheck(self, aid, state, expected_version=None):
        if expected_version is not None and expected_version != state.version:
            return False, ['stale_state_version']
        mask = self.mask(state)
        if not 0 <= aid < len(mask) or not mask[aid]:
            reasons = self.reasons(self.registry.actions[aid], state) if 0 <= aid < len(mask) else ['unknown_action']
            return False, reasons or ['wait_not_needed']
        return True, []
