"""Same-scene deterministic, mask-aware comparison and full event traces."""
import io
import json
from pathlib import Path
import random
import time
from datetime import datetime, timezone
import numpy as np
import yaml
from sb3_contrib.common.maskable.evaluation import evaluate_policy
from src.agents.rule_based import choose_action
from src.agents.masked_dqn import MaskedDQN
from src.agents.maskable_ppo import SessionMaskablePPO
from src.envs.assembly_env import AssemblyEnv
from src.reporting.csv_logger import CSVLogger
from src.reporting.comparison import improvement, summary
from src.training.checkpointing import find_run, hashes, load_checkpoint, atomic_json


def rollout(env, policy="baseline_fixed", seed=101, logger=None, episode_id="evaluation"):
    started = time.perf_counter()
    obs, info = env.reset(seed=seed)
    rng, legal_counts, trace, total = np.random.default_rng(seed), [], [], 0.0
    for _ in range(100000):
        mask = env.action_masks()
        work_legal = [i for i in np.flatnonzero(mask) if "wait" not in env.actions[int(i)].get("name", "").lower()]
        legal_counts.append(len(work_legal))
        if not mask.any():
            info = dict(info, success=False, termination_reason="deadlock", deadlock=True, modeled_makespan_s=None)
            break
        if isinstance(policy, str):
            action = choose_action(env, policy, rng)
        elif isinstance(policy, MaskedDQN):
            action = policy.select_action(obs, mask, deterministic=True)
        else:
            action, _ = policy.predict(obs, deterministic=True, action_masks=mask)
            action = int(action)
        trace.append(action)
        obs, reward, terminated, truncated, info = env.step(action)
        total += reward
        if terminated or truncated:
            break
    else:
        info = dict(info, success=False, termination_reason="evaluation_step_limit", modeled_makespan_s=None)
    info = dict(info)
    info.update({k: getattr(env, k) for k in ("schema_hash", "task_graph_hash", "duration_model_hash", "config_hash")})
    info.update(evaluation_wall_s=time.perf_counter() - started, return_=total, action_trace=trace,
                legal_action_counts=legal_counts,
                meaningful_choice_ratio=sum(n >= 2 for n in legal_counts) / len(legal_counts) if legal_counts else 0)
    if logger:
        for event in env.action_events:
            logger.append("action_events", dict(event, episode_id=episode_id, backend="model",
                          evidence_level=info["evidence_level"], scope=info.get("scope")))
    return info


def evaluate_policy_set(root, scenario, policy, algorithm, logger, checkpoint, config, split="validation", allow_provisional_model=False):
    evaluation_started = time.perf_counter()
    from src.demo_v2.frozen import config_path,verify
    if scenario=='assembly_demo_v2_900s':verify(root)
    evaluation_config = yaml.safe_load(config_path(root,'evaluation.yaml',scenario).read_text(encoding="utf-8"))
    seeds = evaluation_config[f"{split}_seeds"]
    results, improvements, baselines = [], [], []
    for seed in seeds:
        env = AssemblyEnv(scenario=scenario, root=root, allow_provisional_model=allow_provisional_model)
        baseline_result = rollout(env, "baseline_fixed", seed)
        result = rollout(env, policy, seed, logger, f"{split}_{checkpoint}_{seed}")
        if isinstance(policy, SessionMaskablePPO):
            # Exercise the official maskable evaluate API separately as required.
            official_env = AssemblyEnv(scenario=scenario, root=root, allow_provisional_model=allow_provisional_model)
            mean_reward, _ = evaluate_policy(policy, official_env, n_eval_episodes=1, deterministic=True, warn=False)
            result["official_maskable_mean_reward"] = float(mean_reward)
            official_env.close()
        change = improvement(baseline_result, result)
        improvements.append(change)
        baselines.append(baseline_result.get("modeled_makespan_s"))
        result["baseline_makespan_s"] = baseline_result.get("modeled_makespan_s")
        result["improvement_pct"] = change
        result["evaluation_seed"] = seed
        results.append(result)
        logger.append("evaluations", dict(result, algorithm=algorithm, checkpoint=checkpoint,
                      eval_seed=seed, backend="model", split=split, makespan_s=result.get("modeled_makespan_s")))
        env.close()
    aggregate = summary(results)
    aggregate.update(algorithm=algorithm, scenario_id=scenario, backend="model", evidence_level=results[0]["evidence_level"],
                     scope=results[0].get("scope"), split=split,
                     baseline_makespan_s=float(np.mean(baselines)) if all(v is not None for v in baselines) else None,
                     improvement_pct=float(np.mean(improvements)) if all(v is not None for v in improvements) else None,
                     note="Deterministic test fixture. Distinct seeds are not independent generalization tests.")
    logger.append("comparisons", aggregate)
    aggregate["all_no_invalid_execution"] = all(r.get("invalid_actions", 0) == 0 and r.get("safety_rejections", 0) == 0 for r in results)
    aggregate["results"] = results
    aggregate["evaluation_wall_s"] = time.perf_counter() - evaluation_started
    logger.append("timings", dict(algorithm=algorithm, checkpoint=checkpoint, scenario_id=scenario, backend="model",
                  evidence_level=aggregate["evidence_level"], scope=aggregate["scope"], split=split,
                  evaluation_wall_s=aggregate["evaluation_wall_s"], modeled_makespan_s=aggregate["mean_makespan_s"]))
    return aggregate


def evaluate(root, run_id, split="test", checkpoint="best"):
    root = Path(root)
    directory = find_run(root, run_id)
    meta = json.loads((directory / "run.json").read_text(encoding="utf-8"))
    if meta.get("resumable") is False:
        raise ValueError("This run is a rule baseline, not a learned checkpoint; see Baseline_Diagnostics.json")
    from src.demo_v2.frozen import config_path
    config = yaml.safe_load(config_path(root,"dqn.yaml" if meta["algorithm"] == "masked_dqn" else "ppo.yaml",meta['scenario']).read_text(encoding="utf-8"))
    env = AssemblyEnv(scenario=meta["scenario"], root=root, allow_provisional_model=meta["allow_provisional_model"])
    payload = load_checkpoint(directory / "checkpoints" / f"{checkpoint}.pt", hashes(env, config))
    if meta["algorithm"] == "masked_dqn":
        policy = MaskedDQN(env.observation_space.shape[0], env.action_space.n, config)
        policy.load_state_dict(payload["agent"])
    else:
        policy = SessionMaskablePPO.load(io.BytesIO(payload["model_zip"]), env=env, device="cpu")
    result = evaluate_policy_set(root, meta["scenario"], policy, meta["algorithm"], CSVLogger(directory),
                                 checkpoint, config, split, meta["allow_provisional_model"])
    atomic_json(result, directory / f"Evaluation_{split}_{checkpoint}.json")
    print(f"{meta['algorithm']} {result['evidence_level']} {meta['scenario']} {split}: success={result['success_rate']:.2f}; model makespan={result['mean_makespan_s']}; improvement={result['improvement_pct']}; production improvement=NA", flush=True)
    env.close()
    return result


def baseline(root, scenario="assembly_v1", allow_provisional_model=False):
    root = Path(root)
    # Fail the readiness gate before creating a run on a missing actual model.
    env = AssemblyEnv(scenario=scenario, root=root, allow_provisional_model=allow_provisional_model)
    run_id = datetime.now(timezone.utc).strftime("baseline_%Y%m%dT%H%M%S_%f")
    directory = root / "runs" / ("software_test" if env.scenario["evidence_level"] == "SOFTWARE_TEST" else "assembly") / run_id
    logger = CSVLogger(directory)
    results = {}
    for kind in ("baseline_fixed", "baseline_ready_priority", "random_valid"):
        result = rollout(env, kind, 101, logger, kind)
        results[kind] = result
        logger.append("episodes", dict(result, run_id=run_id, session_id="baseline", episode_id=kind,
                      seed=101, backend="model", episode_wall_s=result["evaluation_wall_s"], **{"return": result["return_"]}))
        logger.append("timings", dict(result, algorithm=kind, checkpoint="NA", backend="model", split="baseline"))
    distinct = sorted(set(r["modeled_makespan_s"] for r in results.values() if r.get("modeled_makespan_s") is not None))
    report = {"run_id": run_id, "scenario": scenario, "evidence_level": env.scenario["evidence_level"],
              "results": results, "different_observed_makespans": distinct,
              "meaningful_choices_exclude_wait": True, "production_improvement_pct": None,
              "directory": str(directory)}
    atomic_json(report, directory / "Baseline_Diagnostics.json")
    atomic_json(dict(run_id=run_id, algorithm="baselines", type="baseline", resumable=False, scenario=scenario,
                     evidence_level=env.scenario["evidence_level"], scope=env.scenario["scope"], backend="model",
                     sessions=[], global_steps=0, cumulative_train_wall_s=0, gradient_updates=0,
                     diagnostics_file=str(directory / "Baseline_Diagnostics.json")), directory / "run.json")
    print(json.dumps({k: v for k, v in report.items() if k != "results"}, ensure_ascii=False, indent=2))
    env.close()
    return report
