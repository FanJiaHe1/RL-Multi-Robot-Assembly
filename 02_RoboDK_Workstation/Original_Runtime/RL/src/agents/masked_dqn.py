"""Small explicit DQN: masks exploration, greedy choice and Bellman target.

Single environment, no autoreset. next_obs and next_mask are captured before reset.
Truncation bootstraps; genuine terminal outcomes never bootstrap.
"""
from collections import deque
import random
import numpy as np
import torch
from torch import nn


class MaskedDQN:
    def __init__(self, obs_dim, n_actions, config, device="cpu"):
        self.config = dict(config)
        self.device = torch.device(device)
        self.n_actions = int(n_actions)
        def make_net():
            layers, prev = [], obs_dim
            for width in config["hidden_sizes"]:
                layers.extend([nn.Linear(prev, width), nn.ReLU()])
                prev = width
            layers.append(nn.Linear(prev, n_actions))
            return nn.Sequential(*layers).to(self.device)
        self.online = make_net()
        self.target = make_net()
        self.target.load_state_dict(self.online.state_dict())
        self.target.eval()
        self.optimizer = torch.optim.Adam(self.online.parameters(), lr=config["learning_rate"])
        self.buffer = deque(maxlen=config["buffer_capacity"])
        self.global_steps = 0
        self.updates = 0
        self.last_loss = None

    @property
    def epsilon(self):
        fraction = min(1.0, self.global_steps / max(1, self.config["epsilon_decay_steps"]))
        return self.config["epsilon_start"] + fraction * (self.config["epsilon_end"] - self.config["epsilon_start"])

    def select_action(self, obs, mask, deterministic=False):
        mask = np.asarray(mask, dtype=bool)
        legal = np.flatnonzero(mask)
        if not len(legal):
            raise ValueError("EMPTY_LEGAL_ACTION_MASK")
        if not deterministic and random.random() < self.epsilon:
            return int(random.choice(legal))
        with torch.no_grad():
            q = self.online(torch.as_tensor(obs, dtype=torch.float32, device=self.device).unsqueeze(0))[0]
            q = q.masked_fill(~torch.as_tensor(mask, device=self.device), -torch.inf)
            return int(q.argmax().item())

    def remember(self, obs, action, reward, next_obs, terminated, truncated, next_mask):
        self.buffer.append((np.array(obs, dtype=np.float32, copy=True), int(action), float(reward),
                            np.array(next_obs, dtype=np.float32, copy=True), bool(terminated),
                            bool(truncated), np.array(next_mask, dtype=bool, copy=True)))

    @staticmethod
    def masked_targets(rewards, next_q, terminated, next_masks, gamma=1.0):
        # Avoid max(-inf) for terminal/all-masked rows before multiplying by zero.
        values = next_q.masked_fill(~next_masks, -torch.inf).max(dim=1).values
        values = torch.where(next_masks.any(dim=1) & ~terminated, values, torch.zeros_like(values))
        return rewards + gamma * values

    def update(self):
        if len(self.buffer) < self.config["batch_size"]:
            return None
        batch = random.sample(self.buffer, self.config["batch_size"])
        obs, acts, rewards, nxt, terminal, truncated, masks = zip(*batch)
        def t(x, dtype):
            return torch.as_tensor(np.asarray(x), dtype=dtype, device=self.device)
        with torch.no_grad():
            target = self.masked_targets(t(rewards, torch.float32), self.target(t(nxt, torch.float32)),
                                         t(terminal, torch.bool), t(masks, torch.bool), self.config["gamma"])
        q = self.online(t(obs, torch.float32)).gather(1, t(acts, torch.int64).unsqueeze(1)).squeeze(1)
        loss = nn.functional.smooth_l1_loss(q, target)
        if not torch.isfinite(loss):
            raise FloatingPointError("Non-finite masked DQN loss")
        self.optimizer.zero_grad(set_to_none=True)
        loss.backward()
        nn.utils.clip_grad_norm_(self.online.parameters(), self.config["gradient_clip"])
        self.optimizer.step()
        self.updates += 1
        self.last_loss = float(loss.item())
        return self.last_loss

    def state_dict(self):
        return {"online": self.online.state_dict(), "target": self.target.state_dict(),
                "optimizer": self.optimizer.state_dict(), "replay_buffer": list(self.buffer),
                "global_steps": self.global_steps, "epsilon": self.epsilon,
                "updates": self.updates, "last_loss": self.last_loss, "config": self.config}

    def load_state_dict(self, state):
        if state["config"] != self.config:
            raise ValueError("DQN_CONFIG_MISMATCH")
        self.online.load_state_dict(state["online"])
        self.target.load_state_dict(state["target"])
        self.optimizer.load_state_dict(state["optimizer"])
        self.buffer.clear()
        self.buffer.extend(state["replay_buffer"])
        self.global_steps = state["global_steps"]
        self.updates = state["updates"]
        self.last_loss = state["last_loss"]
        if abs(state["epsilon"] - self.epsilon) > 1e-12:
            raise ValueError("EPSILON_PROGRESS_MISMATCH")
