import glob
import os

import numpy as np
import torch

from ai.bc import MLP, save
from ai.ppo import policy_to_ckpt, train_ppo


def _bc(tmp_path):
    torch.manual_seed(0)
    net = MLP(22, (16, 16))
    p = str(tmp_path / "bc.pt")
    save(net, 22, (16, 16), p)
    return p, net


def test_ppo_runs_1000_steps(tmp_path):
    bc, _ = _bc(tmp_path)
    out = train_ppo(bc, str(tmp_path / "ck"), steps=1000, level=0, n_envs=1, n_steps=250, batch=125)
    assert os.path.exists(out)
    assert glob.glob(str(tmp_path / "ck" / "step_*.zip"))


def test_ppo_resumes_from_checkpoint(tmp_path):
    from stable_baselines3 import PPO
    bc, _ = _bc(tmp_path)
    ck = str(tmp_path / "ck")
    first = train_ppo(bc, ck, steps=500, level=0, n_envs=1, n_steps=250, batch=125)
    n1 = PPO.load(first).num_timesteps
    second = train_ppo(bc, ck, steps=1000, level=0, n_envs=1, n_steps=250, batch=125, resume=True)
    n2 = PPO.load(second).num_timesteps
    assert n1 >= 500 and n2 >= 1000 and n2 > n1, (n1, n2)


def test_ppo_starts_as_the_bc_policy_and_exports_back(tmp_path):
    from stable_baselines3 import PPO
    bc, net = _bc(tmp_path)
    out = train_ppo(bc, str(tmp_path / "ck"), steps=0, level=0, n_envs=1, n_steps=250, batch=125)
    model = PPO.load(out)
    x = np.random.default_rng(0).uniform(-1, 1, (6, 22)).astype(np.float32)
    with torch.no_grad():
        ref = net(torch.from_numpy(x)).numpy()
    got, _ = model.predict(x, deterministic=True)
    assert np.allclose(np.clip(ref, [0, -1], [1, 1]), got, atol=1e-4)
    ck = str(tmp_path / "ppo_as_bc.pt")
    policy_to_ckpt(model, ck)
    back = torch.load(ck, weights_only=False)
    net2 = MLP(back["obs_dim"], back["hidden"])
    net2.load_state_dict(back["state"])
    with torch.no_grad():
        assert np.allclose(net2(torch.from_numpy(x)).numpy(), ref, atol=1e-5)


def test_colab_notebook_is_valid_and_has_the_pipeline_cells():
    import json
    nb = json.load(open(os.path.join(os.path.dirname(__file__), "..", "colab", "train.ipynb")))
    assert nb["nbformat"] == 4
    src = "\n".join("".join(c["source"]) for c in nb["cells"] if c["cell_type"] == "code")
    for needle in ("drive.mount", "npm ci", "dagger(", "train_ppo(", "export_json(", "resume=True"):
        assert needle in src, needle
