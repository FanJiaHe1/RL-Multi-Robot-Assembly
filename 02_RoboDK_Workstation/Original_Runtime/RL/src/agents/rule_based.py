"""Deterministic rules share the environment's legal-action mask."""
import numpy as np


def choose_action(env, kind="baseline_fixed", rng=None):
    legal = np.flatnonzero(env.action_masks())
    if not len(legal):
        raise RuntimeError("No legal action; environment must report deadlock")
    # Wait is only a time-advance fallback and never added to create choices.
    work = [int(i) for i in legal if env.actions[int(i)].get("kind") != "wait"
            and "wait" not in env.actions[int(i)].get("name", "").lower()]
    candidates = work or [int(i) for i in legal]
    if kind == "random_valid":
        return int((rng or np.random.default_rng()).choice(candidates))
    if kind == 'baseline_path_heuristic':
        return min(candidates,key=lambda i:(env.actions[i].get('priority',i),env.registry.duration(i),i))
    if kind == "baseline_ready_priority":
        return min(candidates, key=lambda i: (env.actions[i].get("priority", i), i))
    if kind != "baseline_fixed":
        raise ValueError(f"Unknown rule {kind}")
    return min(candidates)
