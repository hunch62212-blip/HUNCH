import numpy as np

from ai.mission_env import MissionEnv, N_ACTIONS
from ai.mission_train import collect, evaluate, train_bc


def test_mission_env_resets_and_refuses_illegal_choice():
    env = MissionEnv(0)
    try:
        o, _ = env.reset(seed=1)
        assert o.shape == (9,) and np.all(np.abs(o) <= 1)
        _, _, _, _, info = env.step(0)  # hold
        assert info["accepted"] is False
        _, _, _, _, info = env.step(N_ACTIONS + 5)  # out of range
        assert info["accepted"] is False
    finally:
        env.close()


def test_mission_env_is_deterministic_for_one_seed():
    hs = []
    for _ in range(2):
        env = MissionEnv(0)
        try:
            env.reset(seed=3)
            a = env.expert()
            _, _, _, _, info = env.step(a)
            hs.append(info["hash"])
        finally:
            env.close()
    assert hs[0] == hs[1]


def test_bc_decider_matches_the_scripted_rule_on_training_states():
    env = MissionEnv(0)
    try:
        X, Y = collect(env, [0, 1], max_steps=3)
        net = train_bc(X, Y, epochs=300)
        import torch
        with torch.no_grad():
            pred = net(torch.from_numpy(X)).argmax(1).numpy()
        assert (pred == Y).mean() >= 0.9
        assert 0.0 <= evaluate(net, env, [100], max_steps=2) <= 1.0
    finally:
        env.close()
