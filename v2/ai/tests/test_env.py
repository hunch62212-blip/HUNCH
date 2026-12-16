import numpy as np
from ai.env import AegisEnv, OBS_DIM


def test_reset_shape():
    env = AegisEnv(level=0)
    try:
        obs, info = env.reset(seed=1)
        assert obs.shape == (OBS_DIM,) and obs.dtype == np.float32
        assert env.observation_space.contains(obs)
        obs, r, term, trunc, info = env.step(np.array([1.0, 0.0], dtype=np.float32))
        assert obs.shape == (OBS_DIM,) and isinstance(r, float)
        assert "hash" in info and "tick" in info
    finally:
        env.close()


def test_deterministic_hash_for_same_seed():
    def run():
        env = AegisEnv(level=1)
        try:
            env.reset(seed=3)
            h = None
            for i in range(20):
                *_, info = env.step(np.array([0.8, 0.2 if i % 2 else -0.2], dtype=np.float32))
                h = info["hash"]
            return h
        finally:
            env.close()

    assert run() == run()


def test_close_kills_process():
    env = AegisEnv(level=0)
    env.reset(seed=1)
    p = env._proc
    assert p.poll() is None
    env.close()
    assert p.poll() is not None


def test_expert_action_in_range():
    env = AegisEnv(level=0)
    try:
        env.reset(seed=1)
        for _ in range(30):
            env.step(np.array([1.0, 0.0], dtype=np.float32))
        a = env.expert()
        assert a.shape == (2,) and 0.0 <= a[0] <= 1.0 and -1.0 <= a[1] <= 1.0
    finally:
        env.close()
