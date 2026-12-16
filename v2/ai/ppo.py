"""PPO fine-tuning of the behaviour-cloned driver (stable-baselines3), with 10-minute checkpoints and resume.

The PPO actor starts as the BC network (tanh MLP, tanh on the mean) so training begins from the imitation policy, not from noise.
Checkpoints are step_<num_timesteps>.zip in ckpt_dir; resume=True continues the latest one, keeping the step counter.
"""
import glob
import os
import re
import time

import numpy as np
import torch
from torch import nn
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import BaseCallback
from stable_baselines3.common.monitor import Monitor
from stable_baselines3.common.policies import ActorCriticPolicy
from stable_baselines3.common.vec_env import DummyVecEnv, SubprocVecEnv

from ai.env import AegisEnv


class TanhMeanPolicy(ActorCriticPolicy):
    """ActorCriticPolicy whose action mean goes through tanh, like the BC network. Defined at module level so zips can load it."""

    def _build(self, lr_schedule):
        super()._build(lr_schedule)
        self.action_net = nn.Sequential(self.action_net, nn.Tanh())  # same Linear params, so the optimizer stays valid


class RandomSeedEnv(AegisEnv):
    """AegisEnv that draws a fresh scenario seed on every reset (seed 0 would repeat one episode forever)."""

    def __init__(self, level: int = 0, base: int = 0):
        super().__init__(level=level)
        self._rng = np.random.default_rng(10_000 + base)

    def reset(self, *, seed=None, options=None):
        if seed is None:
            seed = int(self._rng.integers(1, 1_000_000))
        return super().reset(seed=seed, options=options)


class TimedCheckpoint(BaseCallback):
    def __init__(self, ckpt_dir: str, every_s: float = 600.0):
        super().__init__()
        self.dir, self.every, self.last = ckpt_dir, every_s, time.monotonic()

    def _on_step(self) -> bool:
        if time.monotonic() - self.last >= self.every:
            self.model.save(os.path.join(self.dir, f"step_{self.num_timesteps}.zip"))
            self.last = time.monotonic()
        return True


def _latest(ckpt_dir: str):
    zs = glob.glob(os.path.join(ckpt_dir, "step_*.zip"))
    return max(zs, key=lambda p: int(re.search(r"step_(\d+)\.zip", p).group(1))) if zs else None


def _make_env(level: int, n_envs: int):
    fns = [(lambda i=i: Monitor(RandomSeedEnv(level, i))) for i in range(n_envs)]
    return DummyVecEnv(fns) if n_envs == 1 else SubprocVecEnv(fns)


def _load_bc(model: PPO, ckpt_in: str) -> None:
    ck = torch.load(ckpt_in, weights_only=False)
    sd, pol = ck["state"], model.policy
    lin = [pol.mlp_extractor.policy_net[0], pol.mlp_extractor.policy_net[2], pol.action_net[0]]
    for i, m in zip((0, 2, 4), lin):
        m.weight.data.copy_(sd[f"net.{i}.weight"])
        m.bias.data.copy_(sd[f"net.{i}.bias"])


def train_ppo(ckpt_in: str, ckpt_dir: str, steps: int, level: int, n_envs: int = 2, resume: bool = False,
              n_steps: int = 512, batch: int = 256, every_s: float = 600.0, seed: int = 0) -> str:
    """Train until model.num_timesteps >= steps (total, not additional). Returns the path of the final checkpoint."""
    os.makedirs(ckpt_dir, exist_ok=True)
    env = _make_env(level, n_envs)
    try:
        last = _latest(ckpt_dir) if resume else None
        if last:
            model = PPO.load(last, env=env, device="cpu")
        else:
            hidden = list(torch.load(ckpt_in, weights_only=False)["hidden"])
            model = PPO(TanhMeanPolicy, env, n_steps=n_steps, batch_size=batch, learning_rate=3e-4, seed=seed, device="cpu", verbose=0,
                        policy_kwargs=dict(net_arch=dict(pi=hidden, vf=hidden), activation_fn=nn.Tanh, log_std_init=-1.5))
            _load_bc(model, ckpt_in)
        remaining = steps - model.num_timesteps
        if remaining > 0:
            model.learn(total_timesteps=remaining, reset_num_timesteps=False, callback=TimedCheckpoint(ckpt_dir, every_s))
        out = os.path.join(ckpt_dir, f"step_{model.num_timesteps}.zip")
        model.save(out)
        return out
    finally:
        env.close()


def policy_to_ckpt(model: PPO, out: str) -> None:
    """Write the PPO actor (mean) in the BC checkpoint format so ai.export.export_json and the TS policy can use it."""
    pol = model.policy
    lin = [pol.mlp_extractor.policy_net[0], pol.mlp_extractor.policy_net[2], pol.action_net[0]]
    state = {}
    for i, m in zip((0, 2, 4), lin):
        state[f"net.{i}.weight"] = m.weight.detach().clone()
        state[f"net.{i}.bias"] = m.bias.detach().clone()
    torch.save({"state": state, "hidden": (lin[0].out_features, lin[1].out_features), "obs_dim": lin[0].in_features}, out)
