"""Episode recorder works before SB3's automatic reset, retaining terminal info."""
from collections import deque
import time
import gymnasium as gym
from sb3_contrib.common.maskable.callbacks import MaskableEvalCallback


class EpisodeRecorder(gym.Wrapper):
    def __init__(self, env, logger, context, episode_start=0, sample_every=100, writer=None):
        super().__init__(env)
        self.logger, self.context = logger, dict(context)
        self.episode_count, self.sample_every = episode_start, sample_every
        self.writer = writer
        self.recent = deque(maxlen=100)
        self.recent_returns = deque(maxlen=100)
        self.last_info = {}
        self.episode_return = 0.0
        self.episode_start_wall = time.perf_counter()
        self.last_success = None
        self.interrupted_partial_episode = False

    def action_masks(self):
        return self.env.action_masks()

    def reset(self, **kwargs):
        self.episode_return = 0.0
        self.episode_start_wall = time.perf_counter()
        self.interrupted_partial_episode = False
        obs, info = self.env.reset(**kwargs)
        self.last_info = info
        return obs, info

    def step(self, action):
        obs, reward, terminated, truncated, info = self.env.step(action)
        self.episode_return += reward
        self.last_info = info
        self.interrupted_partial_episode = not (terminated or truncated)
        if terminated or truncated:
            self.episode_count += 1
            row = dict(self.context, **info)
            row.update(episode_id=self.episode_count, episode_wall_s=time.perf_counter() - self.episode_start_wall,
                       **{"return": self.episode_return})
            self.logger.append("episodes", row)
            self.recent.append(bool(info.get("success")))
            self.recent_returns.append(self.episode_return)
            if info.get("success"):
                self.last_success = info.get("modeled_makespan_s")
            if self.writer:
                self.writer.add_scalar("episode/return", self.episode_return, self.episode_count)
                self.writer.add_scalar("episode/success", bool(info.get("success")), self.episode_count)
                if info.get("success") and info.get("modeled_makespan_s") is not None:
                    self.writer.add_scalar("episode/modeled_makespan_s", info["modeled_makespan_s"], self.episode_count)
            if self.episode_count % self.sample_every == 0 or self.episode_count == 1:
                for event in self.env.action_events:
                    self.logger.append("action_events", dict(event, episode_id=self.episode_count,
                                       backend="model", evidence_level=info["evidence_level"], scope=info.get("scope")))
            for resource, active in (info.get("robot_active_s") or {}).items():
                waits = info.get("robot_wait_s") or {}
                self.logger.append("resource_usage", dict(episode_id=self.episode_count, backend="model",
                                   evidence_level=info["evidence_level"], scope=info.get("scope"),
                                   resource=resource, active_s=active, wait_s=waits.get(resource)))
        return obs, reward, terminated, truncated, info


def maskable_eval_callback(env, directory, frequency):
    # Official mask-aware evaluator. Selection of the authoritative best.pt uses
    # completion/illegal-execution/makespan ordering in the training controller.
    return MaskableEvalCallback(env, best_model_save_path=None, log_path=str(directory),
                                eval_freq=frequency, n_eval_episodes=1, deterministic=True,
                                warn=False, verbose=0)
