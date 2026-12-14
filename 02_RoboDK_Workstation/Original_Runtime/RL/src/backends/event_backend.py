"""The event backend owns logical dispatch. It never imports a robot API."""
from src.core.event_scheduler import EventScheduler


class EventSimulationBackend:
    def __init__(self, scenario, registry, gate):
        self.scheduler = EventScheduler(scenario, registry)
        self.gate = gate
        self.registry = registry

    def dispatch(self, action_id, state, expected_version=None):
        with state.lock:
            allowed, reasons = self.gate.recheck(action_id, state, expected_version)
            if not allowed:
                state.safety_rejections += 1
                return False, reasons
            action = self.registry.actions[action_id]
            if action.get('kind') == 'wait':
                self.scheduler.advance(state)
            else:
                self.scheduler.start(action, state)
            return True, []
