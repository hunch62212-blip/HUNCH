"""Gymnasium wrapper over the headless Node env server (v2/scripts/ai-env.ts), JSON lines over stdio.

Action = [speed fraction, curvature fraction]; the speed channel is clamped to [0, 1] by the sim side, so the space is
Box([0,-1],[1,1]). NaN is treated as stop by the server.
"""
import json
import os
import subprocess

import gymnasium as gym
import numpy as np
from gymnasium import spaces

OBS_DIM = 22  # keep equal to OBS_DIM in v2/src/exec/ai/obs.ts (checked on reset against the server reply)
V2_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))


class AegisEnv(gym.Env):
    metadata = {"render_modes": []}

    def __init__(self, level: int = 0, node: str = "node"):
        self.level = level
        self.node = node
        self._proc = None
        self.observation_space = spaces.Box(-1.0, 1.0, (OBS_DIM,), dtype=np.float32)
        self.action_space = spaces.Box(np.array([0.0, -1.0], np.float32), np.array([1.0, 1.0], np.float32), (2,), dtype=np.float32)

    def _spawn(self):
        self._proc = subprocess.Popen(
            [self.node, "scripts/ai-env.ts"], cwd=V2_DIR, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL, text=True, bufsize=1,
        )

    def _req(self, msg: dict) -> dict:
        if self._proc is None or self._proc.poll() is not None:
            self._spawn()
        self._proc.stdin.write(json.dumps(msg) + "\n")
        self._proc.stdin.flush()
        line = self._proc.stdout.readline()
        if not line:
            raise RuntimeError("env server exited")
        r = json.loads(line)
        if "error" in r:
            raise RuntimeError(r["error"])
        return r

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        r = self._req({"op": "reset", "seed": int(seed or 0), "level": self.level})
        assert r["obsDim"] == OBS_DIM, f"obs dim mismatch: server {r['obsDim']} vs python {OBS_DIM}"
        return np.asarray(r["obs"], np.float32), {"tick": r["tick"]}

    def step(self, action):
        a = [None if not np.isfinite(x) else float(x) for x in np.asarray(action, np.float64).ravel()[:2]]
        r = self._req({"op": "step", "action": a})
        done = bool(r["done"])
        info = {"hash": r["hash"], "tick": r["tick"], "success": bool(r["success"])}
        return np.asarray(r["obs"], np.float32), float(r["reward"]), done and info["success"], done and not info["success"], info

    def expert(self) -> np.ndarray:
        return np.asarray(self._req({"op": "expert"})["action"], np.float32)

    def estop(self) -> None:
        self._req({"op": "estop"})

    def close(self):
        p = self._proc
        if p is not None and p.poll() is None:
            try:
                self._req({"op": "close"})
            except Exception:
                pass
            try:
                p.wait(timeout=5)
            except subprocess.TimeoutExpired:
                p.kill()
        self._proc = None
