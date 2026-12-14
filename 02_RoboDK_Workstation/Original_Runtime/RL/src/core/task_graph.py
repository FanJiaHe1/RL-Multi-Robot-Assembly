"""Versioned task graph. No RoboDK calls or inferred process dependencies."""
import hashlib
import json


class ReadinessError(RuntimeError):
    pass


def stable_hash(value):
    return hashlib.sha256(json.dumps(value, ensure_ascii=False, sort_keys=True,
                                    separators=(',', ':'), allow_nan=False).encode('utf-8')).hexdigest()


class TaskGraph:
    def __init__(self, tasks):
        self.tasks = {t['task_id']: t for t in tasks}
        if len(self.tasks) != len(tasks):
            raise ValueError('Duplicate task_id')
        seen, active, order = set(), set(), []

        def visit(tid):
            if tid not in self.tasks:
                raise ValueError(f'Unknown predecessor {tid}')
            if tid in active:
                raise ValueError(f'Task graph cycle at {tid}')
            if tid in seen:
                return
            active.add(tid)
            for dep in self.tasks[tid].get('predecessors', []):
                visit(dep)
            active.remove(tid)
            seen.add(tid)
            order.append(tid)
        for tid in self.tasks:
            visit(tid)
        self.order = order
        self.hash = stable_hash(tasks)

    def prerequisites_met(self, task_id, state):
        return all(state.task_status.get(tid) == 'COMPLETED'
                   and tid in state.task_evidence
                   for tid in self.tasks[task_id].get('predecessors', []))
