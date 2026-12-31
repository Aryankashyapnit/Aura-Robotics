import math

import numpy as np
import pytest

from backend.training.gym_env_stub import AuraHumanoidsGymEnv, AuraRlConfig


@pytest.fixture
def env():
    env = AuraHumanoidsGymEnv(AuraRlConfig(task="object_grasping"))
    if env.runner.data is None:
        pytest.skip("requires a MuJoCo scene with a movable cube")
    return env


def move_cube_and_step(env):
    env.runner.data.joint("cube_free").qpos[0] += 0.25
    return env.step(np.zeros(env.config.action_dim))


def test_grasp_reward_and_observation_use_current_cube(env):
    initial, _ = env.reset()
    obs, reward, _, _, info = move_cube_and_step(env)
    target = np.array(env.runner.get_state_payload()["cubePosition"]) + [0, 0.03, 0]
    assert target[0] - initial[-3] == pytest.approx(0.25, abs=0.001)
    np.testing.assert_allclose(obs[-3:], target)
    distance = math.dist(obs[-6:-3], target)
    assert info["ee_error_m"] == pytest.approx(distance, abs=0.000051)
    curl = abs(env.runner.angles["j_r_fingers_curl"])
    assert curl < 0.65 and not info["fall"]
    assert reward == pytest.approx(-3 * distance + 0.3 * curl)


def test_explicit_target_only_pins_one_episode(env):
    fixed = (0.1, 0.9, 0.3)
    env.reset(options={"target_pos": fixed})
    obs, *_ = move_cube_and_step(env)
    np.testing.assert_allclose(obs[-3:], fixed)

    env.reset()
    obs, *_ = move_cube_and_step(env)
    assert obs[-3] == pytest.approx(env.runner.get_state_payload()["cubePosition"][0])
