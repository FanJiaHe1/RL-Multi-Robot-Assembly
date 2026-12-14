"""Budgeted, append-only sessions for masked DQN and MaskablePPO.

No model training function imports or connects to RoboDK. A scenario must pass
the event model readiness gate before a run or optimizer is created.
"""
from contextlib import ExitStack
import csv
import io
import json
import math
import os
from pathlib import Path
import random
import signal
import time
import uuid
from datetime import datetime, timezone
from filelock import FileLock
import numpy as np
import torch
import yaml
from torch.utils.tensorboard import SummaryWriter
from src.agents.masked_dqn import MaskedDQN
from src.agents.maskable_ppo import SessionMaskablePPO, make_ppo
from src.envs.assembly_env import AssemblyEnv
from src.reporting.csv_logger import CSVLogger
from src.reporting.session_results import SessionResult
from src.reporting.terminal_dashboard import Dashboard
from src.training.callbacks import EpisodeRecorder, maskable_eval_callback
from src.training.checkpointing import (atomic_json, atomic_torch_save, find_run, hashes,
                                        load_checkpoint, preserve_checkpoint, restore_rng, rng_state)
from src.training.evaluate import evaluate_policy_set


class SessionStop(Exception):
    pass


def utc():
    return datetime.now(timezone.utc).isoformat()


def _load_config(root, algo, scenario=None):
    from src.demo_v2.frozen import config_path
    return yaml.safe_load(config_path(root,"dqn.yaml" if algo in ("dqn", "masked_dqn") else "ppo.yaml",scenario).read_text(encoding="utf-8"))

def check_budget(minutes, max_steps):
    if not math.isfinite(minutes) or minutes <= 0:
        raise ValueError("训练分钟数必须是大于零的有限数值。")
    if max_steps is not None and max_steps <= 0:
        raise ValueError("步数上限必须大于零。")


def train(root, algo, scenario="assembly_v1", minutes=20, seed=7, allow_provisional_model=False, max_steps=None):
    if algo not in ("dqn", "ppo", "masked_dqn", "maskable_ppo"):
        raise ValueError("algo must be dqn or ppo")
    root = Path(root).resolve()
    algorithm = "masked_dqn" if algo in ("dqn", "masked_dqn") else "maskable_ppo"
    result = SessionResult(root, algorithm=algorithm, scenario=scenario)
    with ExitStack() as cleanup, result.recording():
        check_budget(minutes, max_steps)
        env = AssemblyEnv(scenario=scenario, root=root, allow_provisional_model=allow_provisional_model)
        cleanup.callback(env.close)
        if scenario == 'assembly_v1':
            from src.assembly.integration import require_full_baseline
            require_full_baseline(root)
        evidence = env.scenario["evidence_level"]
        run_id = f"{algorithm}_{datetime.now(timezone.utc):%Y%m%dT%H%M%S}_{uuid.uuid4().hex[:6]}"
        directory = root / "runs" / ("software_test" if evidence == "SOFTWARE_TEST" else "assembly") / run_id
        cleanup.enter_context(run_lock(root, run_id))
        directory.mkdir(parents=True)
        meta = {"run_id": run_id, "algorithm": algorithm, "scenario": scenario, "seed": seed,
                "evidence_level": evidence, "backend": "model", "allow_provisional_model": allow_provisional_model,
                "created_at": utc(), "sessions": [], "global_steps": 0, "cumulative_train_wall_s": 0,
                "scope_note": "SOFTWARE_TEST results are not production-line optimization evidence" if evidence == "SOFTWARE_TEST" else "Model estimates only"}
        atomic_json(meta, directory / "run.json")
        result.bind_run(directory, meta)
        return _session(root, directory, meta, env, result, cleanup, minutes, max_steps=max_steps)


def run_lock(root, run_id):
    return FileLock(str(root / ".cache" / f"{run_id}.train.lock"), timeout=0)


def resume(root, run_id, minutes=15, max_steps=None):
    root = Path(root).resolve()
    directory = find_run(root, run_id)
    metadata_path = directory / "run.json"
    meta = json.loads(metadata_path.read_text(encoding="utf-8"))
    result = SessionResult(root, algorithm=meta["algorithm"], scenario=meta["scenario"],
                           evidence_level=meta["evidence_level"], run_id=run_id)
    with ExitStack() as cleanup, result.recording():
        cleanup.enter_context(run_lock(root, run_id))
        check_budget(minutes, max_steps)
        meta = json.loads(metadata_path.read_text(encoding="utf-8"))
        result.bind_run(directory, meta)
        if meta.get("resumable") is False:
            raise ValueError("规则基准没有可续训的模型。")
        env = AssemblyEnv(scenario=meta["scenario"], root=root, allow_provisional_model=meta["allow_provisional_model"])
        cleanup.callback(env.close)
        if meta['scenario'] == 'assembly_v1':
            from src.assembly.integration import require_full_baseline
            require_full_baseline(root)
        return _session(root, directory, meta, env, result, cleanup, minutes, resume_existing=True, max_steps=max_steps)


def _session(root, directory, meta, raw_env, result, cleanup, minutes, resume_existing=False, max_steps=None):
    if meta["evidence_level"] == "SOFTWARE_TEST":
        print(f"场景 {meta['scenario']}（软件示例）。事件环境训练，RoboDK 保持静止。", flush=True)
    elif meta['scenario'] == 'assembly_demo_v1':
        print('场景 assembly_demo_v1 | 模式 模型训练 | 9组件 / 32外装螺钉 / 4处H2.5 | 模型速度60% | ASSEMBLY_DEMO / MODEL_ESTIMATED | 实机时间未测量', flush=True)
    if meta['scenario']=='assembly_demo_v2_900s':
        cleanup.enter_context(FileLock(str(root/'.cache/v2_operation.lock'),timeout=0))
        from src.demo_v2.frozen import verify
        verify(root)
        print('场景 assembly_demo_v2_900s | 模型参考速度70% | 新路径动作空间 | ASSEMBLY_DEMO / MODEL_ESTIMATED',flush=True)
    config = _load_config(root, meta["algorithm"],meta['scenario'])
    if os.environ.get('RL_NIGHT_ACTIVE'):
        atomic_json({'run_id':meta['run_id'],'run_directory':str(directory),'result_folder':str(result.folder),'pid':os.getpid()},Path(os.environ['RL_NIGHT_ACTIVE']))
    torch.set_num_threads(config.get("torch_threads", 1))
    random.seed(meta["seed"])
    np.random.seed(meta["seed"])
    torch.manual_seed(meta["seed"])
    current_hashes = hashes(raw_env, config)
    payload = load_checkpoint(directory / "checkpoints/latest.pt", current_hashes) if resume_existing else None
    if meta['scenario'] in {'assembly_demo_v1','assembly_demo_v2_900s'}:meta['model_hashes']=current_hashes
    session_id = result.session_id
    session_dir = directory / "sessions" / session_id
    session_dir.mkdir(parents=True)
    logger = CSVLogger(directory)
    writer = SummaryWriter(str(directory / "tensorboard" / session_id))
    cleanup.callback(writer.close)
    scope = raw_env.reset(seed=meta["seed"])[1].get("scope", meta["scenario"])
    context = dict(run_id=meta["run_id"], session_id=session_id, scenario_id=meta["scenario"], seed=meta["seed"],
                   backend="model", evidence_level=meta["evidence_level"], scope=scope)
    recorder = EpisodeRecorder(raw_env, logger, context, episode_start=payload["episodes"] if payload else 0,
                               sample_every=config["event_sample_every"], writer=writer)
    recorder.last_info = raw_env.metrics()
    if meta["algorithm"] == "masked_dqn":
        model = MaskedDQN(raw_env.observation_space.shape[0], raw_env.action_space.n, config, config["device"])
        if payload:
            model.load_state_dict(payload["agent"])
    else:
        if payload:
            model = SessionMaskablePPO.load(io.BytesIO(payload["model_zip"]), env=recorder, device=config["device"],
                                            tensorboard_log=str(directory / "tensorboard"))
        else:
            model = make_ppo(recorder, config, meta["seed"], str(directory / "tensorboard"))
    if payload:
        restore_rng(payload["rng"])
    cumulative_before = payload["cumulative_train_wall_s"] if payload else 0.0
    prior_best = payload.get("best_rank") if payload else None
    best_rank = tuple(prior_best) if prior_best else None
    episodes_before = recorder.episode_count
    get_steps = lambda: model.global_steps if isinstance(model, MaskedDQN) else model.num_timesteps
    steps_before = get_steps()
    dashboard = Dashboard(config["dashboard_seconds"])
    started_at, started = utc(), time.perf_counter()
    budget_s = minutes * 60
    overhead = {"eval": 0.0, "checkpoint": 0.0}
    status = {"stop_requested": False, "stop_reason": "budget", "discarded_rollout_steps": 0}
    validation = None
    train_started = None
    overhead_at_start = 0.0
    train_seconds = None
    last_checkpoint = started
    last_evaluation_step = get_steps()
    latest_path = directory / "checkpoints/latest.pt"
    version_path = session_dir / "checkpoint.pt"

    def active_seconds():
        if train_seconds is not None:
            return train_seconds
        if train_started is None:
            return 0.0
        return max(0.0, time.perf_counter() - train_started - (sum(overhead.values()) - overhead_at_start))

    def want_stop():
        if os.environ.get('RL_STOP_FILE') and Path(os.environ['RL_STOP_FILE']).exists():status['stop_requested']=True
        return status["stop_requested"] or time.perf_counter() - started >= budget_s or (max_steps is not None and get_steps() - steps_before >= max_steps)
    def stop_label():
        if status["stop_requested"]:
            return "user_interrupt"
        if max_steps is not None and get_steps() - steps_before >= max_steps:
            return "step_budget"
        return "wall_budget"
    def signal_stop(signum, frame):
        if not status["stop_requested"]:
            status["stop_requested"] = True
            print("正在保存本次结果，请勿关闭窗口", flush=True)

    try:
        old_signal = signal.signal(signal.SIGINT, signal_stop)
    except ValueError:
        pass  # A test may call this function off the main Python thread.
    else:
        cleanup.callback(signal.signal, signal.SIGINT, old_signal)

    def checkpoint(which="latest", final=False):
        nonlocal last_checkpoint
        began = time.perf_counter()
        data = {"checkpoint_format": "central_scheduler_v1", "hashes": current_hashes,
                "algorithm": meta["algorithm"], "scenario": meta["scenario"], "config": config,
                "rng": rng_state(), "global_steps": get_steps(), "episodes": recorder.episode_count,
                "cumulative_train_wall_s": cumulative_before + active_seconds(),
                "normalization": {"kind": "fixed_environment_normalization", "running_statistics": None},
                "best_rank": best_rank, "session_id": session_id,
                "resume_boundary": "new_safe_episode", "discarded_rollout_steps": status["discarded_rollout_steps"]}
        if isinstance(model, MaskedDQN):
            data["agent"] = model.state_dict()
        else:
            stream = io.BytesIO()
            model.save(stream)
            data["model_zip"] = stream.getvalue()
            data["ppo_updates"] = model._n_updates
        try:
            atomic_torch_save(data, directory / "checkpoints" / f"{which}.pt")
            if final:
                preserve_checkpoint(latest_path, version_path)
                result.row["checkpoint_path"] = str(version_path)
        finally:
            overhead["checkpoint"] += time.perf_counter() - began
        last_checkpoint = time.perf_counter()
        return data

    def validate(final=False, select_best=True):
        nonlocal validation, best_rank, last_evaluation_step
        began = time.perf_counter()
        rng = rng_state()
        try:
            validation = evaluate_policy_set(root, meta["scenario"], model, meta["algorithm"], logger,
                                             f"steps_{get_steps()}", config, "validation", meta["allow_provisional_model"])
        finally:
            restore_rng(rng)
            overhead["eval"] += time.perf_counter() - began
        result.add_evaluation(get_steps(), validation, final=final)
        last_evaluation_step = get_steps()
        rank = (validation["success_rate"], int(validation["all_no_invalid_execution"]),
                -validation["mean_makespan_s"] if validation["mean_makespan_s"] is not None else -float("inf"))
        if select_best and (best_rank is None or rank > best_rank):
            best_rank = rank
            checkpoint("best")
        return validation

    def progress(force=False, phase=None):
        if isinstance(model, MaskedDQN):
            optimizer_steps = model.updates
        else:
            adam_state = next(iter(model.policy.optimizer.state.values()), {})
            adam_step = adam_state.get('step', 0)
            optimizer_steps = int(adam_step.item()) if hasattr(adam_step, 'item') else int(adam_step)
        row = dict(result.row, train_wall_s=active_seconds(), total_steps=get_steps(),seed=meta['seed'],
                   session_budget_s=budget_s,session_remaining_s=max(0,budget_s-(time.perf_counter()-started)),
                   episodes_completed=recorder.episode_count - episodes_before,
                   eval_success_rate=validation["success_rate"] if validation else None,
                   policy_makespan_s=validation["mean_makespan_s"] if validation else None,
                   baseline_makespan_s=validation["baseline_makespan_s"] if validation else None,
                   improvement_pct=validation["improvement_pct"] if validation else None,
                   recent_mean_reward=float(np.mean(recorder.recent_returns)) if recorder.recent_returns else None,
                   recent_success_rate=float(np.mean(recorder.recent)) if recorder.recent else None,
                   updates=model.updates if isinstance(model, MaskedDQN) else model._n_updates,
                   optimizer_steps=optimizer_steps,
                   best_checkpoint=str(directory / 'checkpoints/best.pt') if (directory / 'checkpoints/best.pt').exists() else None)
        if isinstance(model, MaskedDQN):
            row.update(epsilon=model.epsilon, loss=model.last_loss)
            if phase is None:
                phase = "训练中" if model.updates else "收集经验"
        else:
            row["updates"] = model._n_updates
        if meta['scenario'] in {'assembly_demo_v1','assembly_demo_v2_900s'}:
            row.update(demo_components=len(raw_env.state.completed_placements),
                       demo_screws=len(raw_env.state.completed_screws),
                       demo_current=','.join(raw_env.actions[e[1]]['name'] for e in raw_env.state.events) or '等待派发/回合边界',
                       demo_clock=raw_env.state.time)
        if dashboard.update(row, phase or "训练中", force=force):
            atomic_json(dict(row,heartbeat_utc=utc(),pid=os.getpid(),session_elapsed_s=time.perf_counter()-started),directory/'runtime_progress.json')
            fields = ['algorithm','scenario','run_id','session_id','seed','session_elapsed_s','train_wall_s',
                      'total_steps','episodes_completed','updates','optimizer_steps','recent_mean_reward','recent_success_rate',
                      'eval_success_rate','policy_makespan_s','baseline_makespan_s','improvement_pct',
                      'best_checkpoint','result_folder']
            path = result.folder / 'Training_Progress.csv'
            exists = path.exists()
            with path.open('a', encoding='utf-8' if exists else 'utf-8-sig', newline='') as handle:
                progress_writer = csv.DictWriter(handle, fieldnames=fields, extrasaction='ignore')
                if not exists:
                    progress_writer.writeheader()
                progress_writer.writerow({k: 'NA' if row.get(k) is None else row[k] for k in fields} | {
                    'seed': meta['seed'], 'session_elapsed_s': time.perf_counter() - started})

    def begin_training():
        nonlocal train_started, overhead_at_start
        train_started = time.perf_counter()
        overhead_at_start = sum(overhead.values())
        result.row["actual_training_started"] = True
        progress(force=True)

    def learn_dqn():
        obs, _ = recorder.reset(seed=meta["seed"])
        while not want_stop():
            if train_started is None:
                begin_training()
            mask = recorder.action_masks()
            if not mask.any():
                raise RuntimeError("Training environment returned a nonterminal deadlock")
            action = model.select_action(obs, mask)
            nxt, reward, terminated, truncated, _ = recorder.step(action)
            # Capture terminal/timeout observation and mask BEFORE any reset.
            next_mask = recorder.action_masks()
            model.remember(obs, action, reward, nxt, terminated, truncated, next_mask)
            model.global_steps += 1
            if model.global_steps >= config["learning_starts"] and model.global_steps % config["train_every"] == 0:
                loss = model.update()
                if loss is not None:
                    logger.append("losses", dict(context, algorithm=meta["algorithm"], global_steps=get_steps(), updates=model.updates, loss=loss, epsilon=model.epsilon))
                    writer.add_scalar("train/loss", loss, get_steps())
                    writer.add_scalar("train/epsilon", model.epsilon, get_steps())
            if model.global_steps % config["target_update_interval"] == 0:
                model.target.load_state_dict(model.online.state_dict())
            obs = nxt
            if terminated or truncated:
                obs, _ = recorder.reset()
            if get_steps() - last_evaluation_step >= config["evaluation_steps"]:
                validate()
            if time.perf_counter() - last_checkpoint >= config["checkpoint_seconds"]:
                checkpoint()
            progress()

    caught_error = None
    try:
        # Establish same-scope deterministic fixed baseline and first candidate score.
        validate(select_best=False)
        if isinstance(model, MaskedDQN):
            learn_dqn()
        elif not want_stop():
            eval_env = AssemblyEnv(scenario=meta["scenario"], root=root, allow_provisional_model=meta["allow_provisional_model"])
            callback = maskable_eval_callback(eval_env, session_dir / "maskable_eval", config["evaluation_steps"])
            # Count official callback evaluation separately from optimizer training.
            original_eval_step = callback._on_step
            def metered_eval_step():
                due = callback.eval_freq > 0 and callback.n_calls % callback.eval_freq == 0
                began = time.perf_counter()
                result = original_eval_step()
                if due:
                    overhead["eval"] += time.perf_counter() - began
                progress()
                return result
            callback._on_step = metered_eval_step
            def after_update(updated_model):
                values = updated_model.logger.name_to_value
                logger.append("losses", dict(context, algorithm=meta["algorithm"], global_steps=get_steps(), updates=model._n_updates,
                              loss=values.get("train/loss"), policy_loss=values.get("train/policy_gradient_loss"),
                              value_loss=values.get("train/value_loss"), entropy_loss=values.get("train/entropy_loss")))
                for metric in ("loss", "policy_gradient_loss", "value_loss", "entropy_loss"):
                    value = values.get(f"train/{metric}")
                    if value is not None:
                        writer.add_scalar(f"train/{metric}", value, get_steps())
                if get_steps() - last_evaluation_step >= config["evaluation_steps"]:
                    validate()
                if time.perf_counter() - last_checkpoint >= config["checkpoint_seconds"]:
                    checkpoint()
                progress()
                if want_stop():
                    status["stop_reason"] = stop_label()
                    raise SessionStop()
            model.after_update_hook = after_update
            try:
                # Fixed LR is independent of this large logical upper bound.
                # Budget/interrupt exits only after rollout + optimizer update.
                begin_training()
                model.learn(total_timesteps=10**12, reset_num_timesteps=False, callback=callback, tb_log_name=session_id, progress_bar=False)
            except SessionStop:
                pass
            finally:
                model.after_update_hook = None
                eval_env.close()
        status["stop_reason"] = stop_label()
    except KeyboardInterrupt:
        status["stop_reason"] = "user_interrupt_immediate"
        if not isinstance(model, MaskedDQN):
            status["discarded_rollout_steps"] = int(getattr(model.rollout_buffer, "pos", 0))
    except Exception as exc:
        status["stop_reason"] = f"error:{type(exc).__name__}:{exc}"
        caught_error = exc
    train_seconds = active_seconds()
    final_cumulative = cumulative_before + train_seconds
    result.row.update(train_wall_s=train_seconds, cumulative_train_wall_s=final_cumulative,
                      total_steps=get_steps(), steps_added=get_steps() - steps_before)
    if train_started is None:
        result.row.update(eval_wall_s=overhead["eval"], save_wall_s=overhead["checkpoint"])
        if caught_error is not None:
            raise caught_error
        result.finish("not_started", reason=status["stop_reason"])
        return dict(meta, status="NOT_STARTED", last_session=result.row)

    try:
        if caught_error is None:
            try:
                final = validate(final=True)
                result.row.update(eval_success_rate=final["success_rate"], baseline_makespan_s=final["baseline_makespan_s"],
                                  policy_makespan_s=final["mean_makespan_s"], improvement_pct=final["improvement_pct"])
            except Exception as exc:
                status["stop_reason"] = f"error:{type(exc).__name__}:{exc}"
                caught_error = exc
        checkpoint(final=True)
    finally:
        result.row.update(eval_wall_s=overhead["eval"], save_wall_s=overhead["checkpoint"])

    final_row = dict(context, algorithm=meta["algorithm"], started_at=started_at, ended_at=utc(),
                     stop_reason=status["stop_reason"], session_wall_s=time.perf_counter() - started,
                     train_wall_s=train_seconds, eval_wall_s=overhead["eval"], checkpoint_wall_s=overhead["checkpoint"],
                     cumulative_train_wall_s=final_cumulative, global_steps_start=steps_before, global_steps_end=get_steps(),
                     checkpoint_path=str(version_path), discarded_rollout_steps=status["discarded_rollout_steps"])
    logger.append("sessions", final_row)
    meta.update(global_steps=get_steps(), cumulative_train_wall_s=final_cumulative, episodes=recorder.episode_count,
                hashes=current_hashes, latest_checkpoint=str(latest_path), last_session=final_row,
                gradient_updates=model.updates if isinstance(model, MaskedDQN) else model._n_updates)
    meta["sessions"].append(session_id)
    atomic_json(meta, directory / "run.json")
    atomic_json(final_row, session_dir / "session.json")
    summary = (f"# 训练会话总结\n\n实验 {meta['run_id']}，会话 {session_id}。\n\n"
               f"算法 {meta['algorithm']}，后端 model，等级 {meta['evidence_level']}，范围 {scope}。\n\n"
               f"本次训练 {train_seconds:.6f} 秒，验证 {overhead['eval']:.6f} 秒，保存 {overhead['checkpoint']:.6f} 秒。"
               f"累计训练 {final_cumulative:.6f} 秒。全局步数 {steps_before} → {get_steps()}。\n\n"
               f"本次完成回合 {recorder.episode_count - episodes_before}，梯度更新累计 {meta['gradient_updates']}。"
               f"停止原因 {status['stop_reason']}。丢弃的未完成 PPO rollout 步数 {status['discarded_rollout_steps']}。\n\n"
               f"验证结果 `{json.dumps({k:v for k,v in (validation or {}).items() if k != 'results'}, ensure_ascii=False)}`\n\n"
               f"保存位置 `{version_path}`。续训从新的安全 episode 边界开始。未完成的当前 episode 不计为工艺失败。\n\n"
               "时间来源见相应场景的 duration_model 和 operation_durations.csv。模型逻辑时间与训练墙钟独立。"
               "软件测试小图的成功和改善不代表完整三机器人装配完成或提速。当前完整产线改善为 NA。\n")
    (session_dir / "Session_Summary_CN.md").write_text(summary, encoding="utf-8")
    (directory / "Session_Summary_CN.md").write_text(summary, encoding="utf-8")
    if caught_error:
        raise caught_error
    result.finish("interrupted" if status["stop_reason"].startswith("user_interrupt") or status["stop_requested"] else "completed")
    progress(force=True, phase="已保存")
    return dict(meta, result_folder=str(result.folder))
