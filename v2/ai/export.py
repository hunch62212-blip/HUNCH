"""Export a BC/PPO checkpoint to the JSON the TypeScript policy loads (v2/src/exec/ai/policy.ts)."""
import json

import numpy as np
import torch

from ai.bc import MLP


def export_json(ckpt: str, out: str) -> None:
    ck = torch.load(ckpt, weights_only=False)
    net = MLP(ck["obs_dim"], ck["hidden"])
    net.load_state_dict(ck["state"])
    layers = [m for m in net.net if isinstance(m, torch.nn.Linear)]
    js = {
        "obsDim": ck["obs_dim"],
        "hidden": list(ck["hidden"]),
        "layers": [{"w": m.weight.detach().double().tolist(), "b": m.bias.detach().double().tolist()} for m in layers],
    }
    json.dump(js, open(out, "w"))


def write_parity_fixture(path: str, seed: int = 0, n: int = 12) -> None:
    """A small random net plus inputs (incl. the +-1 corners) and the PyTorch outputs; the TS test must reproduce them to 1e-5."""
    torch.manual_seed(seed)
    net = MLP(22, (16, 16))
    rng = np.random.default_rng(seed)
    x = rng.uniform(-1, 1, (n, 22)).astype(np.float32)
    x[0], x[1] = 1.0, -1.0
    with torch.no_grad():
        y = net(torch.from_numpy(x)).numpy()
    import tempfile, os
    with tempfile.TemporaryDirectory() as d:
        save_to = os.path.join(d, "f.pt")
        torch.save({"state": net.state_dict(), "hidden": (16, 16), "obs_dim": 22}, save_to)
        export_json(save_to, os.path.join(d, "f.json"))
        policy = json.load(open(os.path.join(d, "f.json")))
    json.dump({"policy": policy, "inputs": x.astype(np.float64).tolist(), "outputs": y.astype(np.float64).tolist()}, open(path, "w"))


if __name__ == "__main__":
    import sys
    if sys.argv[1] == "fixture":
        write_parity_fixture(sys.argv[2])
    else:
        export_json(sys.argv[1], sys.argv[2])
