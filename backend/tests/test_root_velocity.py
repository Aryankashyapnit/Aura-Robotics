import pytest

from backend.training.gym_env_stub import AuraHumanoidsGymEnv, AuraRlConfig

pytest.importorskip("mujoco")


@pytest.mark.parametrize(
    "axis, actuator, gain",
    [
        (3, "act_l_ankle_pitch", 0.25),
        (4, "act_l_ankle_roll", 0.22),
    ],
)
def test_balance_uses_pelvis_angular_velocity(axis, actuator, gain):
    runner = AuraHumanoidsGymEnv().runner

    def command(joint, speed):
        runner.reset()
        runner.data.joint(joint).qvel[axis] = speed
        runner.step(runner.model.opt.timestep)
        return float(runner.data.actuator(actuator).ctrl[0])

    baseline = command("root_free", 0.0)
    assert command("cube_free", 0.2) == pytest.approx(baseline)
    assert command("root_free", 0.2) == pytest.approx(baseline + gain * 0.2)


def test_stepping_rewards_robot_motion_not_cube_motion(monkeypatch):
    env = AuraHumanoidsGymEnv(AuraRlConfig(task="controlled_stepping"))
    # Freeze integration to isolate the velocity term from contacts and position.
    monkeypatch.setattr(env.runner, "step", lambda dt: None)

    def reward(joint, speed):
        env.reset()
        env.runner.data.joint(joint).qvel[1] = -speed
        return env.step({})[1]

    baseline = reward("root_free", 0.0)
    assert reward("cube_free", env.config.target_walk_vel_mps) == pytest.approx(
        baseline
    )
    assert reward("root_free", env.config.target_walk_vel_mps) > baseline
