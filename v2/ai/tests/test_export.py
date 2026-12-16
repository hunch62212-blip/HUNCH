import json

import numpy as np
import torch

from ai.bc import MLP, save
from ai.export import export_json, write_parity_fixture


def np_forward(js, x):
    for i, L in enumerate(js["layers"]):
        x = np.tanh(np.asarray(L["w"]) @ x + np.asarray(L["b"]))
    return x


def test_export_roundtrip(tmp_path):
    torch.manual_seed(1)
    net = MLP(22, (16, 8))
    save(net, 22, (16, 8), str(tmp_path / "a.pt"))
    export_json(str(tmp_path / "a.pt"), str(tmp_path / "a.json"))
    js = json.load(open(tmp_path / "a.json"))
    assert js["obsDim"] == 22 and js["hidden"] == [16, 8] and len(js["layers"]) == 3
    x = np.random.default_rng(0).uniform(-1, 1, 22).astype(np.float32)
    with torch.no_grad():
        ref = net(torch.from_numpy(x)[None])[0].numpy()
    assert np.allclose(np_forward(js, x.astype(np.float64)), ref, atol=1e-5)


def test_parity_fixture_written(tmp_path):
    write_parity_fixture(str(tmp_path / "p.json"))
    f = json.load(open(tmp_path / "p.json"))
    assert len(f["inputs"]) == len(f["outputs"]) >= 8 and f["policy"]["obsDim"] == 22
