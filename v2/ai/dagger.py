"""DAgger: roll out the learner, label every visited state with the scripted expert (env op 'expert'), aggregate, retrain.

Round 0 rolls out the expert itself (beta = 1) to seed the dataset. Each later round rolls out the current learner. The returned
list holds the success rate of the learner trained on all data so far, measured on the same seeds before it is retrained:
rates[0] is the learner after expert-only data, rates[k] after k DAgger rounds.
"""
import json

import numpy as np
import torch

from ai.bc import MLP, train_bc
from ai.env import AegisEnv


def rollout(env: AegisEnv, seed: int, act_fn, max_steps: int):
    """One episode. act_fn(obs) -> action, or None to drive the expert's own action. Returns (obs rows, expert labels, success)."""
    obs, _ = env.reset(seed=seed)
    xs, ys, ok = [], [], False
    for _ in range(max_steps):
        label = env.expert()
        xs.append(obs)
        ys.append(label)
        obs, _r, term, trunc, _info = env.step(label if act_fn is None else act_fn(obs))
        if term or trunc:
            ok = bool(term)
            break
    return xs, ys, ok


def _write(path_bin: str, xs, ys, level: int, seeds) -> None:
    rows = np.concatenate([np.asarray(xs, np.float32), np.asarray(ys, np.float32)], 1)
    rows.tofile(path_bin)
    json.dump({"obsDim": rows.shape[1] - 2, "n": len(rows), "seeds": list(seeds), "level": level}, open(path_bin.rsplit(".", 1)[0] + ".json", "w"))


def _policy(ckpt: str):
    ck = torch.load(ckpt, weights_only=False)
    net = MLP(ck["obs_dim"], ck["hidden"])
    net.load_state_dict(ck["state"])
    net.eval()

    def act(obs):
        with torch.no_grad():
            return net(torch.from_numpy(np.asarray(obs, np.float32))[None])[0].numpy()

    return act


def dagger(rounds: int, seeds_per_round: int, level: int, ckpt: str, epochs: int = 30, hidden: tuple = (128, 128), max_steps: int = 6000) -> list:
    data_bin = ckpt.rsplit(".", 1)[0] + ".bin"
    seeds = list(range(seeds_per_round))
    env = AegisEnv(level=level)
    xs, ys, rates = [], [], []
    try:
        for s in seeds:  # round 0: expert demonstrations
            x, y, _ = rollout(env, s, None, max_steps)
            xs += x
            ys += y
        for r in range(rounds + 1):
            _write(data_bin, xs, ys, level, seeds)
            train_bc(data_bin, ckpt, epochs=epochs, hidden=hidden, seed=r)
            act, wins = _policy(ckpt), 0
            for s in seeds:
                x, y, ok = rollout(env, s, act, max_steps)
                xs += x
                ys += y
                wins += ok
            rates.append(wins / len(seeds))
        _write(data_bin, xs, ys, level, seeds)
    finally:
        env.close()
    return rates
