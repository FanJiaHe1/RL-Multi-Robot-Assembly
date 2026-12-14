"""Deterministic discrete-event scheduler. Task booleans alone never prove completion."""
import heapq


class EventScheduler:
    def __init__(self, scenario, registry):
        self.scenario, self.registry = scenario, registry
        self.event_log = []

    def start(self, action, state):
        aid, tid = action['action_id'], action['task_id']
        duration = self.registry.duration(aid)
        before = state.fingerprint()
        for resource in action['reserved_resources']:
            if resource in state.resource_owners:
                raise RuntimeError('Resource changed after safety recheck')
            state.resource_owners[resource] = aid
        for item, count in action.get('inventory_consumption', {}).items():
            state.inventory[item] -= count
        state.action_status[aid] = 'RUNNING'
        if action.get('alternative_group'):
            for other in self.scenario['required_action_groups'][action['alternative_group']]:
                if other!=aid:state.action_status[other]='EXCLUDED'
        state.task_status[tid] = 'RUNNING'
        heapq.heappush(state.events, (state.time + duration, aid, state.time))
        state.version += 1
        self.event_log.append({'action_id': aid, 'task_id': tid, 'robot_id': action['robot_id'],
                               'start_process_s': state.time, 'end_process_s': None,
                               'planned_end_process_s': state.time + duration,
                               'resources': action['reserved_resources'], 'state_before': before,
                               'state_after': None, 'duration_source': action['duration_source'],
                               'execution_status': 'STARTED', 'evidence_level': self.scenario['evidence_level'],
                               'scope': self.scenario['scope']})

    def advance(self, state):
        if not state.events:
            raise RuntimeError('Cannot advance time without future events')
        next_time = state.events[0][0]
        if next_time <= state.time:
            raise RuntimeError('Nonpositive event time advance')
        state.time = next_time
        while state.events and abs(state.events[0][0] - next_time) <= 1e-9:
            end, aid, start = heapq.heappop(state.events)
            action = self.registry.actions[aid]
            tid = action['task_id']
            if aid in state.completion_evidence or state.action_status[aid] != 'RUNNING':
                raise RuntimeError('Duplicate/non-running completion event')
            for resource in action['reserved_resources']:
                if state.resource_owners.get(resource) != aid:
                    raise RuntimeError('Resource lease lost before completion')
                del state.resource_owners[resource]
            screws = set(action.get('screws', []))
            if screws & state.completed_screws:
                raise RuntimeError('Screw completion counted twice')
            state.completed_screws.update(screws)
            clamps=set(action.get('internal_clamps', []))
            if clamps & state.completed_internal_clamps:
                raise RuntimeError('Internal clamp counted twice')
            state.completed_internal_clamps.update(clamps)
            if action.get('kind') == 'placement':
                state.completed_placements.add(tid)
            robot = action['robot_id']
            if robot in state.robot_active_s:
                state.robot_active_s[robot] += end - start
                state.robot_positions[robot] = action['end_state'].get('position', 'HOME')
                if 'tool_mode' in action['end_state']:
                    state.tool_modes[robot] = action['end_state']['tool_mode']
            conveyor = action.get('conveyor_id')
            if conveyor:
                state.conveyor_active_s[conveyor] = state.conveyor_active_s.get(conveyor, 0.0) + end - start
                state.conveyor_positions[conveyor] = action['end_state'].get('position_mm', 0.0)
            for material in action['end_state'].get('materials_ready', []):
                state.material_ready[material] = True
            for axis, position in action['end_state'].get('conveyor_positions', {}).items():
                state.conveyor_positions[axis] = position
            for axis, seconds in action['end_state'].get('internal_conveyor_active_s', {}).items():
                state.conveyor_active_s[axis] = state.conveyor_active_s.get(axis, 0.0) + seconds
            state.completion_evidence[aid] = {'event': 'MODEL_POSTCONDITIONS_PASSED', 'start': start,
                                              'end': end, 'evidence_level': self.scenario['evidence_level'],
                                              'postconditions': action['postconditions']}
            state.action_status[aid] = 'COMPLETED'
            siblings = [a['action_id'] for a in self.registry.actions
                        if a['task_id'] == tid and a.get('kind') != 'wait']
            if all(x in state.completion_evidence or state.action_status[x]=='EXCLUDED' for x in siblings):
                state.task_status[tid] = 'COMPLETED'
                state.task_evidence[tid] = {'completed_action_ids': [x for x in siblings if x in state.completion_evidence], 'end': end}
            state.version += 1
            event = next(x for x in reversed(self.event_log) if x['action_id'] == aid)
            event.update(execution_status='MODEL_COMPLETED', end_process_s=end, state_after=state.fingerprint())
