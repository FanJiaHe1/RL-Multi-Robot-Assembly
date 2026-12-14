"""Authoritative logical state, event-backed completion, and repeatable reset."""
import copy
from dataclasses import dataclass, field
from threading import RLock
from .task_graph import stable_hash


@dataclass
class StateStore:
    scenario_hash: str = ''
    time: float = 0.0
    version: int = 0
    task_status: dict = field(default_factory=dict)
    action_status: dict = field(default_factory=dict)
    events: list = field(default_factory=list)
    resource_owners: dict = field(default_factory=dict)
    inventory: dict = field(default_factory=dict)
    robot_positions: dict = field(default_factory=dict)
    tool_modes: dict = field(default_factory=dict)
    conveyor_positions: dict = field(default_factory=dict)
    material_ready: dict = field(default_factory=dict)
    completed_screws: set = field(default_factory=set)
    completed_placements: set = field(default_factory=set)
    completed_internal_clamps: set = field(default_factory=set)
    completion_evidence: dict = field(default_factory=dict)
    task_evidence: dict = field(default_factory=dict)
    robot_active_s: dict = field(default_factory=dict)
    conveyor_active_s: dict = field(default_factory=dict)
    invalid_actions: int = 0
    safety_rejections: int = 0
    deadlock: bool = False
    error: str | None = None
    lock: object = field(default_factory=RLock, repr=False)

    @property
    def process_time_s(self):
        return self.time

    @classmethod
    def initial(cls, scenario):
        state = cls()
        state.scenario_hash = stable_hash(scenario)
        state.task_status = {t['task_id']: 'PENDING' for t in scenario['tasks']}
        state.action_status = {a['action_id']: 'PENDING' for a in scenario['actions'] if a.get('kind') != 'wait'}
        state.inventory = copy.deepcopy(scenario.get('initial_inventory', {}))
        state.robot_positions = {r: 'HOME' for r in scenario.get('robots', [])}
        state.tool_modes = copy.deepcopy(scenario.get('initial_tool_modes', {}))
        state.conveyor_positions = copy.deepcopy(scenario.get('initial_conveyors', {}))
        state.material_ready = copy.deepcopy(scenario.get('initial_material_ready', {}))
        state.robot_active_s = {r: 0.0 for r in scenario.get('robots', [])}
        state.conveyor_active_s = {r: 0.0 for r in scenario.get('conveyors', [])}
        return state

    def fingerprint(self):
        return stable_hash({k: (sorted(v) if isinstance(v, set) else v)
                            for k, v in vars(self).items() if k != 'lock'})

    def product_complete(self, scenario):
        required = scenario['required_tasks']
        return (not self.error and not self.events
                and all(self.task_status.get(t) == 'COMPLETED' and t in self.task_evidence for t in required)
                and set(scenario.get('required_placements', [])) <= self.completed_placements
                and set(scenario.get('required_screws', [])) <= self.completed_screws
                and set(scenario.get('required_internal_clamps', [])) <= self.completed_internal_clamps
                and all(a in self.completion_evidence for a in scenario['required_action_ids'])
                and all(sum(a in self.completion_evidence for a in ids)==1 for ids in scenario.get('required_action_groups',{}).values()))
