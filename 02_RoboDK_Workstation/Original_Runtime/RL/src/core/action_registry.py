"""Stable numbered actions and explicit, scope-specific verification states."""
import math
from .task_graph import ReadinessError, stable_hash

STATUSES = {'VERIFIED_EXECUTABLE', 'IMPLEMENTED_NOT_VERIFIED', 'MODEL_ONLY',
            'BLOCKED', 'NOT_IMPLEMENTED', 'DEMO_EXECUTABLE'}
REQUIRED = ('action_id', 'name', 'task_id', 'robot_id', 'tool_id', 'program_or_callable',
            'preconditions', 'postconditions', 'reserved_resources', 'start_state_requirements',
            'end_state', 'duration_source', 'duration_model', 'path_evidence', 'verification_status')


class ActionRegistry:
    def __init__(self, actions):
        self.actions = sorted(actions, key=lambda x: x['action_id'])
        if [a['action_id'] for a in self.actions] != list(range(len(actions))):
            raise ValueError('Action IDs must be unique contiguous stable integers')
        for a in actions:
            missing = set(REQUIRED) - set(a)
            if missing:
                raise ValueError(f'Action {a.get("name")} missing {sorted(missing)}')
            if a['verification_status'] not in STATUSES:
                raise ValueError('Unknown action verification status')
            if a['robot_id'] is not None and a['robot_id'] not in a['reserved_resources']:
                raise ValueError(f'Robot {a["robot_id"]} must be exclusively reserved')
        self.hash = stable_hash(self.actions)

    def diagnostic_scope(self, action_id):
        """A source association is not permission to execute a production task."""
        if type(action_id) is not int or not 0 <= action_id < len(self.actions):
            raise ReadinessError('Unknown action ID')
        binding = self.actions[action_id].get('robodk_binding', {})
        scope = binding.get('diagnostic_scope')
        if not scope or not binding.get('diagnostic_callable'):
            raise ReadinessError('No registered diagnostic interface for this action')
        return scope

    def validate_alternatives(self, groups):
        used=set()
        for name, ids in groups.items():
            if len(ids)<2 or len(set(ids))!=len(ids) or used.intersection(ids):
                raise ValueError('Invalid alternative action group')
            if any(type(i)!=int or not 0<=i<len(self.actions) for i in ids):raise ValueError('Unknown alternative action')
            base=self.actions[ids[0]]
            for i in ids:
                a=self.actions[i]
                if a.get('alternative_group')!=name or a.get('kind')=='wait':raise ValueError('Alternative group mismatch')
                for key in ['task_id','robot_id','screws','internal_clamps','inventory_consumption','reserved_resources','end_state','start_state_requirements','postconditions']:
                    if a.get(key)!=base.get(key):raise ValueError('Alternative routes must preserve assembly postconditions: '+key)
            used.update(ids)
        if used!={a['action_id'] for a in self.actions if a.get('alternative_group')}:
            raise ValueError('Unregistered alternative action')

    def duration(self, action_id):
        value = self.actions[action_id]['duration_model'].get('duration_s')
        if not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
            raise ReadinessError(f'Missing positive duration for {self.actions[action_id]["name"]}')
        return float(value)

    def readiness_issues(self, scenario, allow_provisional=False):
        issues = list(scenario.get('blockers', []))
        demo = scenario.get('scenario_id') in {'assembly_demo_v1','assembly_demo_v2_900s'}
        if demo and (not scenario.get('MODEL_READY') or scenario.get('PHYSICAL_VALIDATION_STATUS') != 'NOT_VALIDATED'):
            issues.append('Demo requires explicit model readiness and NOT_VALIDATED physical status')
        if scenario['evidence_level'] == 'MODEL_ESTIMATED' and not demo:
            issues.append('MODEL_ESTIMATED is limited to the explicitly separate assembly demo')
        for a in self.actions:
            if a.get('kind') == 'wait':
                continue
            name = a['name']
            if a['verification_status'] == 'DEMO_EXECUTABLE' and not demo:
                issues.append(f'{name}: demo execution is not strict validation')
            if a['verification_status'] in {'BLOCKED', 'NOT_IMPLEMENTED', 'IMPLEMENTED_NOT_VERIFIED'}:
                issues.append(f'{name}: {a["verification_status"]}')
            try:
                self.duration(a['action_id'])
            except ReadinessError as exc:
                issues.append(str(exc))
            dm = a['duration_model']
            expected_status = {'SOFTWARE_TEST': {'SOFTWARE_TEST'},
                               'CALIBRATED_MODEL': {'CALIBRATED'},
                               'PROVISIONAL_MODEL': {'PROVISIONAL', 'CALIBRATED'},
                               'MODEL_ESTIMATED': {'MODEL_ESTIMATED'}}
            if dm.get('status') not in expected_status.get(scenario['evidence_level'], set()):
                issues.append(f'{name}: duration status is inconsistent with evidence level')
            if not a['duration_source'] or not dm.get('measurement_scope'):
                issues.append(f'{name}: missing duration provenance/boundary')
            if dm.get('status') == 'PROVISIONAL' and (not allow_provisional or not dm.get('uncertainty') or not dm.get('basis')):
                issues.append(f'{name}: provisional parameters not explicitly authorized/documented')
        if scenario['evidence_level'] == 'PROVISIONAL_MODEL' and not allow_provisional:
            issues.append('PROVISIONAL_MODEL requires --allow-provisional-model')
        return issues
