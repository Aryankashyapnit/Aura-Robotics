import numpy as np

from backend.training.gym_env_stub import AuraHumanoidsGymEnv, AuraRlConfig


def test_explicit_target_only_applies_to_one_episode():
    env = AuraHumanoidsGymEnv(AuraRlConfig(task="arm_reaching"))
    initial, _ = env.reset(seed=42)
    target = [0.1, 0.8, 0.4]
    custom, _ = env.reset(options={"target_pos": target})
    np.testing.assert_allclose(custom[-3:], target)
    restored, _ = env.reset(seed=42)
    np.testing.assert_array_equal(restored, initial)


def test_tracking_episode_starts_from_the_same_target_after_motion():
    env = AuraHumanoidsGymEnv(AuraRlConfig(task="target_tracking"))
    initial, _ = env.reset(seed=42)
    moved, *_ = env.step({})
    assert not np.array_equal(moved[-3:], initial[-3:])
    restored, _ = env.reset(seed=42)
    np.testing.assert_array_equal(restored, initial)
