"""Only successful, same-scope paired results may form an improvement."""
import statistics


def improvement(baseline, policy):
    for key in ("scenario_id", "evidence_level", "task_graph_hash", "duration_model_hash", "config_hash", "scope"):
        if not baseline.get(key) or not policy.get(key) or baseline[key] != policy[key]:
            return None
    if not baseline.get("success") or not policy.get("success"):
        return None
    a, b = baseline.get("modeled_makespan_s"), policy.get("modeled_makespan_s")
    if a is None or b is None or a <= 0:
        return None
    return 100 * (a - b) / a


def summary(rows):
    values = [r["modeled_makespan_s"] for r in rows if r.get("success") and r.get("modeled_makespan_s") is not None]
    return {"success_rate": sum(bool(r.get("success")) for r in rows) / len(rows) if rows else 0,
            "mean_makespan_s": statistics.mean(values) if values else None,
            "median_makespan_s": statistics.median(values) if values else None,
            "std_makespan_s": statistics.pstdev(values) if values else None,
            "timeouts": sum(str(r.get("termination_reason", "")).upper() in ("TIME_LIMIT", "STEP_LIMIT", "PROCESS_TIME_LIMIT", "EVALUATION_STEP_LIMIT", "TRUNCATED") for r in rows),
            "deadlocks": sum(bool(r.get("deadlock")) for r in rows), "samples": len(rows)}
