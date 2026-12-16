"""Behaviour cloning: fit an MLP (tanh output) to expert [obs..., speedFrac, curvFrac] rows (see v2/scripts/ai-record.ts)."""
import json

import numpy as np
import torch
from torch import nn


class MLP(nn.Module):
    """obs -> tanh MLP -> 2 outputs in [-1, 1]. Small by design (<= 2 M params)."""

    def __init__(self, obs_dim: int, hidden=(128, 128)):
        super().__init__()
        layers, d = [], obs_dim
        for h in hidden:
            layers += [nn.Linear(d, h), nn.Tanh()]
            d = h
        layers += [nn.Linear(d, 2), nn.Tanh()]
        self.net = nn.Sequential(*layers)

    def forward(self, x):
        return self.net(x)


def load_rows(data_path: str):
    hdr = json.load(open(data_path.rsplit(".", 1)[0] + ".json"))
    d = hdr["obsDim"]
    rows = np.fromfile(data_path, dtype=np.float32).reshape(-1, d + 2)
    return rows[:, :d], rows[:, d:], hdr


def save(net: MLP, obs_dim: int, hidden, path: str) -> None:
    torch.save({"state": net.state_dict(), "hidden": tuple(hidden), "obs_dim": obs_dim}, path)


def train_bc(data_path: str, out_ckpt: str, epochs: int = 30, hidden: tuple = (128, 128), seed: int = 0, lr: float = 3e-3) -> float:
    """Train and checkpoint; returns the final validation MSE (last 10 % of rows held out, no shuffling across the split)."""
    torch.manual_seed(seed)
    x, y, hdr = load_rows(data_path)
    n_val = max(1, len(x) // 10)
    xt, yt, xv, yv = map(torch.from_numpy, (x[:-n_val], y[:-n_val], x[-n_val:], y[-n_val:]))
    net = MLP(hdr["obsDim"], hidden)
    opt = torch.optim.Adam(net.parameters(), lr=lr)
    g = torch.Generator().manual_seed(seed)
    for _ in range(epochs):
        perm = torch.randperm(len(xt), generator=g)
        for i in range(0, len(xt), 256):
            idx = perm[i:i + 256]
            loss = nn.functional.mse_loss(net(xt[idx]), yt[idx])
            opt.zero_grad()
            loss.backward()
            opt.step()
    with torch.no_grad():
        val = float(nn.functional.mse_loss(net(xv), yv))
    save(net, hdr["obsDim"], hidden, out_ckpt)
    return val
