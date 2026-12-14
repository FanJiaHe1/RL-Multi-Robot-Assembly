"""Append-only CSVs. NA is distinct from zero; full precision stays on disk."""
import csv
import json
import math
from pathlib import Path

SCHEMAS = {
    "sessions": "run_id session_id algorithm backend evidence_level scope started_at ended_at stop_reason session_wall_s train_wall_s eval_wall_s checkpoint_wall_s cumulative_train_wall_s global_steps_start global_steps_end checkpoint_path discarded_rollout_steps",
    "episodes": "run_id session_id episode_id scenario_id seed backend evidence_level scope success termination_reason tasks_completed tasks_required screws_completed screws_required modeled_makespan_s robodk_estimated_makespan_s episode_wall_s return robot_active_s robot_wait_s conveyor_active_s invalid_actions safety_rejections collisions deadlock",
    "evaluations": "algorithm checkpoint scenario_id eval_seed backend evidence_level scope split success makespan_s baseline_makespan_s improvement_pct task_graph_hash duration_model_hash config_hash invalid_actions safety_rejections termination_reason",
    "action_events": "episode_id action_id task_id robot_id start_process_s end_process_s resources state_before state_after duration_source execution_status backend evidence_level scope",
    "losses": "run_id session_id algorithm backend evidence_level scope global_steps updates loss epsilon policy_loss value_loss entropy_loss",
    "resource_usage": "episode_id backend evidence_level scope resource active_s wait_s",
    "comparisons": "algorithm scenario_id backend evidence_level scope split success_rate mean_makespan_s median_makespan_s std_makespan_s baseline_makespan_s improvement_pct timeouts deadlocks samples note",
    "timings": "algorithm checkpoint scenario_id backend evidence_level scope split evaluation_wall_s replay_wall_s training_wall_s modeled_makespan_s robodk_estimated_makespan_s",
}


def cell(value):
    if value is None or isinstance(value, float) and not math.isfinite(value):
        return "NA"
    if isinstance(value, (dict, list, tuple)):
        return json.dumps(value, ensure_ascii=False, sort_keys=True)
    return value


class CSVLogger:
    def __init__(self, directory):
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=True)
        for name in SCHEMAS:
            path = self.directory / f"{name}.csv"
            if not path.exists():
                with path.open("w", encoding="utf-8-sig", newline="") as f:
                    csv.DictWriter(f, fieldnames=SCHEMAS[name].split()).writeheader()
            else:
                with path.open(encoding="utf-8-sig", newline="") as f:
                    actual = next(csv.reader(f), [])
                if actual != SCHEMAS[name].split():
                    raise ValueError(f"CSV_SCHEMA_MISMATCH: {path}. Preserve and explicitly migrate before appending.")

    def append(self, table, row):
        with (self.directory / f"{table}.csv").open("a", encoding="utf-8", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=SCHEMAS[table].split(), extrasaction="ignore")
            writer.writerow({k: cell(row.get(k)) for k in SCHEMAS[table].split()})

    def read(self, table):
        with (self.directory / f"{table}.csv").open(encoding="utf-8-sig", newline="") as f:
            return list(csv.DictReader(f))
