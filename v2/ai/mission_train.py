"""Phase 2 training: behaviour-clone the scripted top-level rule (classification), then fine-tune with PPO on the same env.
BC first (cheap, makes PPO start from a safe decider); PPO optional via ppo_steps > 0.
"""
import numpy as np
import torch
from torch import nn

from ai.mission_env import MISSION_OBS_DIM, N_ACTIONS, MissionEnv


def collect(env: MissionEnv, seeds, max_steps: int = 40):
    X, Y = [], []
    for s in seeds:
        o, _ = env.reset(seed=int(s))
        for _ in range(max_steps):
            a = env.expert()
            X.append(o)
            Y.append(a)
            o, _, term, trunc, _ = env.step(a)
            if term or trunc:
                break
    return np.asarray(X, np.float32), np.asarray(Y, np.int64)


def train_bc(X, Y, hidden=(32, 32), epochs: int = 200, seed: int = 0) -> nn.Module:
    torch.manual_seed(seed)
    layers, d = [], MISSION_OBS_DIM
    for h in hidden:
        layers += [nn.Linear(d, h), nn.Tanh()]
        d = h
    net = nn.Sequential(*layers, nn.Linear(d, N_ACTIONS))
    opt = torch.optim.Adam(net.parameters(), 3e-3)
    xt, yt = torch.from_numpy(X), torch.from_numpy(Y)
    for _ in range(epochs):
        opt.zero_grad()
        nn.functional.cross_entropy(net(xt), yt).backward()
        opt.step()
    return net


def greedy(net: nn.Module, obs: np.ndarray) -> int:
    with torch.no_grad():
        return int(net(torch.from_numpy(obs.astype(np.float32))).argmax())


def evaluate(net: nn.Module, env: MissionEnv, seeds, max_steps: int = 40) -> float:
    ok = 0
    for s in seeds:
        o, _ = env.reset(seed=int(s))
        for _ in range(max_steps):
            o, _, term, trunc, info = env.step(greedy(net, o))
            if term or trunc:
                ok += int(info["success"])
                break
    return ok / max(1, len(seeds))


def train(seeds=range(0, 8), eval_seeds=range(100, 104), level: int = 0, out: str = "mission_bc.pt") -> float:
    env = MissionEnv(level)
    try:
        X, Y = collect(env, seeds)
        net = train_bc(X, Y)
        torch.save(net.state_dict(), out)
        return evaluate(net, env, eval_seeds)
    finally:
        env.close()
