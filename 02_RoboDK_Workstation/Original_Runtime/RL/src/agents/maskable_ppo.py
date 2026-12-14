"""Single-process sb3-contrib policy, with a hook after a completed update."""
from sb3_contrib import MaskablePPO


class SessionMaskablePPO(MaskablePPO):
    after_update_hook = None

    def train(self):
        super().train()
        if self.after_update_hook is not None:
            self.after_update_hook(self)

    def _excluded_save_params(self):
        return super()._excluded_save_params() + ["after_update_hook"]


def make_ppo(env, config, seed, tensorboard_log=None):
    return SessionMaskablePPO(
        "MlpPolicy", env, learning_rate=float(config["learning_rate"]), gamma=float(config["gamma"]),
        gae_lambda=float(config["gae_lambda"]), n_steps=int(config["n_steps"]),
        batch_size=int(config["batch_size"]), n_epochs=int(config["n_epochs"]),
        ent_coef=float(config["ent_coef"]), clip_range=float(config["clip_range"]),
        vf_coef=float(config["vf_coef"]), max_grad_norm=float(config["max_grad_norm"]),
        policy_kwargs={"net_arch": dict(pi=config["hidden_sizes"], vf=config["hidden_sizes"])},
        seed=seed, device=config.get("device", "cpu"), verbose=0, tensorboard_log=tensorboard_log,
    )
