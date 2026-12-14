"""Gymnasium central scheduler with deterministic time and pure action masks."""
import copy
import json
from pathlib import Path
import gymnasium as gym
import numpy as np
import yaml
from gymnasium import spaces
from src.core.action_registry import ActionRegistry
from src.core.safety_gate import SafetyGate
from src.core.state_store import StateStore
from src.core.task_graph import ReadinessError, TaskGraph, stable_hash
from src.backends.event_backend import EventSimulationBackend

PROJECT_ROOT = Path(__file__).resolve().parents[2]


def load_scenario(scenario='assembly_v1', root=None):
    root = Path(root or PROJECT_ROOT).resolve()
    if isinstance(scenario, dict):
        return copy.deepcopy(scenario)
    if scenario in {'software_test', 'software_test_v1'}:
        return yaml.safe_load((root / 'tests/fixtures/software_test.yaml').read_text(encoding='utf-8'))
    if scenario in {'assembly_demo_v1','assembly_demo_v2_900s'}:
        if scenario == 'assembly_demo_v2_900s':
            from src.demo_v2.frozen import scenario_path
            path = scenario_path(root)
        else:path = root / 'config/assembly_demo_v1.yaml'
        return yaml.safe_load(path.read_text(encoding='utf-8'))
    if scenario != 'assembly_v1':
        raise ValueError(f'Unknown scenario {scenario!r}')
    result = yaml.safe_load((root / 'config/environment.yaml').read_text(encoding='utf-8'))
    result['tasks'] = yaml.safe_load((root / 'config/tasks.yaml').read_text(encoding='utf-8'))['tasks']
    result['actions'] = yaml.safe_load((root / 'config/actions.yaml').read_text(encoding='utf-8'))['actions']
    result['resources'] = yaml.safe_load((root / 'config/resources.yaml').read_text(encoding='utf-8'))['resources']
    result['reward'] = yaml.safe_load((root / 'config/reward.yaml').read_text(encoding='utf-8'))
    return result


class AssemblyEnv(gym.Env):
    metadata = {'render_modes': []}

    def __init__(self, scenario='assembly_v1', root=None, allow_provisional_model=False,
                 max_steps=None, record_events=True):
        super().__init__()
        self.scenario = load_scenario(scenario, root)
        self.graph = TaskGraph(self.scenario['tasks'])
        self.registry = ActionRegistry(self.scenario['actions'])
        known_action_ids = {a['action_id'] for a in self.registry.actions if a.get('kind') != 'wait'}
        if not set(self.scenario['required_action_ids']) <= known_action_ids:
            raise ValueError('Required completion action missing from registry')
        for a in self.registry.actions:
            if a.get('kind') != 'wait' and a['task_id'] not in self.graph.tasks:
                raise ValueError(f'Action references unknown task {a["task_id"]}')
        groups = self.scenario.get('required_action_groups', {})
        self.registry.validate_alternatives(groups)
        assigned_screws = [s for a in self.registry.actions if not a.get('alternative_group') or
                           a['action_id'] == groups[a['alternative_group']][0] for s in a.get('screws', [])]
        if len(assigned_screws) != len(set(assigned_screws)):
            raise ValueError('Screw appears in multiple completion actions')
        for tid in self.scenario['required_tasks']:
            if not any(a['task_id'] == tid and a.get('kind') != 'wait' for a in self.registry.actions):
                raise ReadinessError(f'Required task {tid} has no implementation/action')
        issues = self.registry.readiness_issues(self.scenario, allow_provisional_model)
        if issues:
            raise ReadinessError('Scenario cannot run: ' + '; '.join(issues))
        reward = self.scenario['reward']
        total_duration = sum(self.registry.duration(a['action_id']) for a in self.registry.actions if a.get('kind') != 'wait')
        if reward['T_ref'] <= 0 or reward['failure_penalty'] <= total_duration / reward['T_ref'] - reward['success_bonus']:
            raise ValueError('Reward scale could prefer an immediate failure to a valid full episode')
        self.actions = self.registry.actions
        self.task_graph_hash = self.graph.hash
        self.duration_model_hash = stable_hash([{'action_id': a['action_id'], 'source': a['duration_source'],
                                                 'model': a['duration_model']} for a in self.actions])
        self.config_hash = stable_hash(self.scenario)
        self.schema_hash = stable_hash({'observation_schema': 'logical-v1', 'scenario': self.config_hash,
                                       'action_registry': self.registry.hash, 'task_graph': self.task_graph_hash,
                                       'duration_model': self.duration_model_hash})
        self.max_steps = int(max_steps or self.scenario.get('max_steps', 256))
        self.record_events = record_events
        self.action_space = spaces.Discrete(len(self.actions))
        self.gate = SafetyGate(self.scenario, self.graph, self.registry)
        self.state = StateStore.initial(self.scenario)
        self.backend = EventSimulationBackend(self.scenario, self.registry, self.gate)
        self.steps, self._done, self._return = 0, False, 0.0
        self.termination_reason = 'RUNNING'
        self.legal_action_counts = []
        self.observation_names = self._observation_names()
        self.observation_space = spaces.Box(low=0.0, high=np.inf,
                                           shape=(len(self.observation_names),), dtype=np.float32)

    @property
    def action_events(self):
        return self.backend.scheduler.event_log

    def _observation_names(self):
        names = []
        for t in self.scenario['tasks']:
            names.extend([f'task:{t["task_id"]}:status', f'task:{t["task_id"]}:prerequisites'])
        for a in self.actions:
            names.extend([f'action:{a["action_id"]}:status', f'action:{a["action_id"]}:remaining'])
        for r in self.scenario.get('robots', []):
            names.extend([f'robot:{r}:busy', f'robot:{r}:position_class', f'robot:{r}:tool_class'])
        names.extend(f'resource:{r}' for r in self.scenario['resources'])
        names.extend(f'inventory:{x}' for x in sorted(self.scenario.get('initial_inventory', {})))
        names.extend(f'conveyor:{x}' for x in sorted(self.scenario.get('initial_conveyors', {})))
        names.extend(f'material:{x}' for x in sorted(self.scenario.get('initial_material_ready', {})))
        names.extend(['placement_fraction', 'fastening_fraction', 'fault', 'process_time_normalized'])
        return names

    def _observe(self):
        s, values = self.state, []
        codes = {'PENDING': 0.0, 'RUNNING': 0.5, 'COMPLETED': 1.0, 'EXCLUDED': 0.75}
        ref = self.scenario['reward']['T_ref']
        for t in self.scenario['tasks']:
            values.extend([codes[s.task_status[t['task_id']]], float(self.graph.prerequisites_met(t['task_id'], s))])
        remaining = {aid: max(0.0, end - s.time) / ref for end, aid, _ in s.events}
        for a in self.actions:
            values.extend([codes.get(s.action_status.get(a['action_id']), 0.0), remaining.get(a['action_id'], 0.0)])
        positions = self.scenario.get('position_classes', ['HOME', 'WORK', 'OUTPUT'])
        tools = self.scenario.get('tool_classes', ['NONE', 'GRIPPER', 'H3', 'H4', 'H5'])
        for r in self.scenario.get('robots', []):
            values.extend([float(r in s.resource_owners), positions.index(s.robot_positions[r]) / max(1, len(positions)-1),
                           tools.index(s.tool_modes.get(r, 'NONE')) / max(1, len(tools)-1)])
        values.extend(float(r in s.resource_owners) for r in self.scenario['resources'])
        values.extend(s.inventory[x] / max(1, self.scenario['initial_inventory'][x]) for x in sorted(s.inventory))
        values.extend(s.conveyor_positions[x] / self.scenario.get('conveyor_position_scale_mm', 1000.0)
                      for x in sorted(s.conveyor_positions))
        values.extend(float(s.material_ready[x]) for x in sorted(s.material_ready))
        values.extend([len(s.completed_placements) / max(1, len(self.scenario.get('required_placements', []))),
                       len(s.completed_screws) / max(1, len(self.scenario.get('required_screws', []))),
                       float(bool(s.error)), s.time / ref])
        return np.asarray(values, dtype=np.float32)

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        self.action_space.seed(seed)
        self.state = StateStore.initial(self.scenario)
        self.backend = EventSimulationBackend(self.scenario, self.registry, self.gate)
        self.steps, self._done, self._return = 0, False, 0.0
        self.termination_reason = 'RUNNING'
        self.legal_action_counts = []
        if not self.gate.mask(self.state).any() and not self.state.events:
            self.state.deadlock = True
            self.state.error = 'DEADLOCK_NO_FUTURE_EVENT'
        return self._observe(), self.metrics()

    def action_masks(self):
        # After a time limit, retain the actual final-state mask for bootstrapping.
        if self.termination_reason in {'PRODUCT_COMPLETE', 'INVALID_ACTION', 'SAFETY_REJECTED', 'DEADLOCK', 'EXECUTION_ERROR'}:
            return np.zeros(self.action_space.n, dtype=bool)
        return self.gate.mask(self.state)

    def step(self, action):
        if self._done:
            raise RuntimeError('Episode ended; call reset before step')
        old_time = self.state.time
        self.steps += 1
        legal_count = sum(bool(v) and self.actions[i].get('kind') != 'wait' for i, v in enumerate(self.action_masks()))
        self.legal_action_counts.append(legal_count)
        terminal, truncated, failure = False, False, False
        if self.state.deadlock:
            terminal, failure = True, True
            self.termination_reason = 'DEADLOCK'
        elif not self.action_space.contains(action) or not self.action_masks()[int(action)]:
            self.state.invalid_actions += 1
            self.state.safety_rejections += 1
            self.state.error = 'ILLEGAL_ACTION'
            terminal, failure = True, True
            self.termination_reason = 'INVALID_ACTION'
        else:
            try:
                ok, reasons = self.backend.dispatch(int(action), self.state, expected_version=self.state.version)
                if not ok:
                    self.state.error = ','.join(reasons)
                    terminal, failure = True, True
                    self.termination_reason = 'SAFETY_REJECTED'
            except Exception as exc:
                self.state.error = f'{type(exc).__name__}: {exc}'
                terminal, failure = True, True
                self.termination_reason = 'EXECUTION_ERROR'
            if not terminal and self.state.product_complete(self.scenario):
                terminal = True
                self.termination_reason = 'PRODUCT_COMPLETE'
            elif not terminal and not self.gate.mask(self.state).any() and not self.state.events:
                self.state.deadlock = True
                self.state.error = 'DEADLOCK_NO_FUTURE_EVENT'
                terminal, failure = True, True
                self.termination_reason = 'DEADLOCK'
            elif not terminal and self.steps >= self.max_steps:
                truncated = True
                self.termination_reason = 'STEP_LIMIT'
            elif not terminal and self.state.time >= self.scenario.get('max_process_time_s', float('inf')):
                truncated = True
                self.termination_reason = 'PROCESS_TIME_LIMIT'
        config = self.scenario['reward']
        reward = -(self.state.time - old_time) / config['T_ref']
        if terminal and not failure:
            reward += config['success_bonus']
        if failure:
            reward -= config['failure_penalty']
        self._done = terminal or truncated
        self._return += reward
        return self._observe(), float(reward), terminal, truncated, self.metrics()

    def metrics(self):
        s = self.state
        complete = self.termination_reason == 'PRODUCT_COMPLETE' and s.product_complete(self.scenario)
        required = self.scenario['required_tasks']
        masks = self.action_masks()
        robot_active = dict(s.robot_active_s)
        conveyor_active = dict(s.conveyor_active_s)
        for end, aid, start in s.events:
            action = self.actions[aid]
            elapsed = max(0.0, min(s.time, end) - start)
            if action['robot_id'] in robot_active:
                robot_active[action['robot_id']] += elapsed
            if action.get('conveyor_id'):
                conveyor = action['conveyor_id']
                conveyor_active[conveyor] = conveyor_active.get(conveyor, 0.0) + elapsed
        return {'scenario_id': self.scenario['scenario_id'], 'backend': 'model',
                'evidence_level': self.scenario['evidence_level'], 'scope': self.scenario['scope'],
                'success': complete, 'termination_reason': self.termination_reason,
                'tasks_completed': sum(t in s.task_evidence for t in required), 'tasks_required': len(required),
                'screws_completed': len(s.completed_screws), 'screws_required': len(self.scenario.get('required_screws', [])),
                'modeled_makespan_s': s.time if complete else None, 'robodk_estimated_makespan_s': None,
                'process_time_s': s.time, 'return': self._return,
                'invalid_actions': s.invalid_actions, 'safety_rejections': s.safety_rejections,
                'collisions': None, 'energy': None, 'deadlock': s.deadlock,
                'legal_action_count': int(masks.sum()),
                'nonwait_legal_action_count': sum(bool(v) and self.actions[i].get('kind') != 'wait' for i,v in enumerate(masks)),
                'robot_active_s': robot_active,
                'robot_wait_s': {r: max(0.0, s.time - active) for r, active in robot_active.items()},
                'conveyor_active_s': conveyor_active,
                'task_graph_hash': self.task_graph_hash, 'duration_model_hash': self.duration_model_hash,
                'config_hash': self.config_hash, 'schema_hash': self.schema_hash,
                'error': s.error, 'state_version': s.version, 'decision_legal_counts': list(self.legal_action_counts)}
