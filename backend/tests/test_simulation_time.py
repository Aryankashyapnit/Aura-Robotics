import pytest

from backend.simulation.mujoco_runner import AuraSimulationRunner


def test_sixty_control_frames_advance_one_second_of_physics():
    runner = AuraSimulationRunner()
    if runner.model is None:
        pytest.skip("Requires MuJoCo and the AURA model")
    for _ in range(60):
        runner.step()
    assert runner.data.time == pytest.approx(1.0)
    assert runner.sim_time == pytest.approx(runner.data.time)


def test_reset_discards_fractional_step_remainder():
    runner = AuraSimulationRunner()
    if runner.model is None:
        pytest.skip("Requires MuJoCo and the AURA model")
    runner.step()
    first = runner.data.time
    runner.reset()
    runner.step()
    assert runner.data.time == pytest.approx(first)
    assert runner.sim_time == pytest.approx(first)
