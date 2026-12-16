"""Gymnasium env for the phase-2 mission decider (server: v2/scripts/ai-mission-env.ts). Discrete action: 0 = hold, i = start MISSION_IDS[i-1]."""
import json
import os
import subprocess

import gymnasium as gym
import numpy as np
from gymnasium import spaces

MISSION_OBS_DIM = 9  # keep equal to MISSION_OBS_DIM in v2/src/exec/ai/mission_obs.ts (checked on reset)
N_ACTIONS = 14  # hold + 13 missions (checked on reset)
V2_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))


class MissionEnv(gym.Env):
    metadata = {"render_modes": []}

    def __init__(self, level: int = 0, node: str = "node"):
        self.level, self.node, self._proc = level, node, None
        self.observation_space = spaces.Box(-1.0, 1.0, (MISSION_OBS_DIM,), dtype=np.float32)
        self.action_space = spaces.Discrete(N_ACTIONS)

    def _req(self, msg: dict) -> dict:
        if self._proc is None or self._proc.poll() is not None:
            self._proc = subprocess.Popen([self.node, "scripts/ai-mission-env.ts"], cwd=V2_DIR, stdin=subprocess.PIPE,
                                          stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1)
        self._proc.stdin.write(json.dumps(msg) + "\n")
        self._proc.stdin.flush()
        line = self._proc.stdout.readline()
        if not line:
            raise RuntimeError("mission env server exited")
        r = json.loads(line)
        if "error" in r:
            raise RuntimeError(r["error"])
        return r

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        r = self._req({"op": "reset", "seed": int(seed or 0), "level": self.level})
        assert r["obsDim"] == MISSION_OBS_DIM and len(r["actions"]) == N_ACTIONS, "mission env dims differ from the server"
        return np.asarray(r["obs"], np.float32), {}

    def step(self, action):
        r = self._req({"op": "step", "action": int(action)})
        info = {"accepted": r["accepted"], "reason": r["reason"], "t": r["t"], "hash": r["hash"], "success": r["success"]}
        done = bool(r["done"])
        return np.asarray(r["obs"], np.float32), float(r["reward"]), done and info["success"], done and not info["success"], info

    def expert(self) -> int:
        return int(self._req({"op": "expert"})["action"])

    def close(self):
        p = self._proc
        if p is not None and p.poll() is None:
            try:
                self._req({"op": "close"})
            except Exception:
                p.kill()
            p.wait(timeout=5)
        self._proc = None
