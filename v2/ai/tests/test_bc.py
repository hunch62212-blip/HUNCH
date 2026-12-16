import json

import numpy as np
import torch

from ai.bc import MLP, train_bc

OBS = 22


def toy(tmp_path, n=4000):
    rng = np.random.default_rng(0)
    x = rng.uniform(-1, 1, (n, OBS)).astype(np.float32)
    y = np.stack([np.clip(0.5 + 0.4 * x[:, 0] - 0.3 * x[:, 1], 0, 1), np.clip(0.7 * x[:, 2] + 0.2 * x[:, 3], -1, 1)], 1).astype(np.float32)
    rows = np.concatenate([x, y], 1).astype(np.float32)
    p = tmp_path / "toy.bin"
    p.write_bytes(rows.tobytes())
    (tmp_path / "toy.json").write_text(json.dumps({"obsDim": OBS, "n": n, "seeds": [0], "level": 0}))
    return str(p)


def test_bc_fits_linear_toy(tmp_path):
    mse = train_bc(toy(tmp_path), str(tmp_path / "bc.pt"), epochs=40)
    assert mse < 0.01


def test_bc_saves_checkpoint(tmp_path):
    out = tmp_path / "bc.pt"
    train_bc(toy(tmp_path, 500), str(out), epochs=2, hidden=(16, 16))
    ck = torch.load(out, weights_only=False)
    assert ck["hidden"] == (16, 16) and ck["obs_dim"] == OBS
    net = MLP(ck["obs_dim"], ck["hidden"])
    net.load_state_dict(ck["state"])
    y = net(torch.zeros(3, OBS))
    assert y.shape == (3, 2) and bool((y.abs() <= 1).all())
