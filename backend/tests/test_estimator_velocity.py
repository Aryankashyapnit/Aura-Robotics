import mujoco
import pytest

from backend.controllers.state_estimator import ContactAwareStateEstimator
from backend.simulation.mujoco_runner import AuraSimulationRunner


def test_com_velocity_is_independent_of_polling_and_cube_motion():
    runner = AuraSimulationRunner()
    model, data = runner.model, runner.data
    estimator = ContactAwareStateEstimator()
    data.joint("root_free").qvel[:3] = [0.3, -0.2, 0.0]
    data.joint("cube_free").qvel[:3] = [1.2, 0.0, 0.0]
    mujoco.mj_forward(model, data)

    for dt in (1 / 60, 1 / 20):
        state = estimator.estimate(model, data, dt)
        assert state["groundTruth"]["comVelMjcf"] == pytest.approx([0.3, -0.2, 0.0])

    runner.reset()
    assert estimator.estimate(model, data)["groundTruth"]["comVelMjcf"] == [0.0] * 3


def test_torso_rate_includes_waist_rotation_and_excludes_cube_spin():
    runner = AuraSimulationRunner()
    model, data = runner.model, runner.data
    data.joint("cube_free").qvel[3] = 1.0
    data.joint("j_waist_yaw").qvel[0] = 0.6
    mujoco.mj_forward(model, data)
    state = ContactAwareStateEstimator().estimate(model, data)
    assert state["angularVelRadS"] == pytest.approx([0.0, 0.0, 0.6])


def test_articulated_motion_contributes_to_subtree_velocity():
    runner = AuraSimulationRunner()
    model, data = runner.model, runner.data
    data.joint("j_waist_pitch").qvel[0] = 1.0
    mujoco.mj_forward(model, data)
    reported = ContactAwareStateEstimator().estimate(model, data)["groundTruth"][
        "comVelMjcf"
    ]
    # Independent numerical derivative along the joint velocity vector.
    pelvis = model.body("link_pelvis").id
    start = data.subtree_com[pelvis].copy()
    mujoco.mj_integratePos(model, data.qpos, data.qvel, 1e-6)
    mujoco.mj_forward(model, data)
    expected = (data.subtree_com[pelvis] - start) / 1e-6
    assert reported == pytest.approx(expected, abs=0.000051)
