from types import SimpleNamespace

import numpy as np
import pytest

from backend.controllers.mpc_controller import LipmMpcController


@pytest.mark.parametrize("status", [None, "solved inaccurate", "unsolved"])
def test_commands_and_predictions_respect_each_support_region(monkeypatch, status):
    controller = LipmMpcController(horizon=4, time_limit_s=1.0)
    bounds = [
        (0.0, 0.0, 0.0, 0.0),
        (0.01, 0.01001, -0.01, -0.01),
        (-0.1, 0.1, -0.1, 0.1),
        (0.0, 0.0, 0.0, 0.0),
    ]
    if status is not None:
        result = SimpleNamespace(
            info=SimpleNamespace(status=status), x=np.full(8, 0.02)
        )
        monkeypatch.setattr(controller._prob, "solve", lambda: result)

    com = np.array([0.1, 0.2])
    vel = np.zeros(2)
    ref = np.zeros((4, 2))
    output = controller.solve(com, vel, ref, ref, ref, bounds)
    assert output["usedFallback"] is (status == "unsolved")
    assert output["zmpCommandXy"] == [0.0, 0.0]
    trajectory = np.array(output["zmpTrajectoryXy"])
    for (x, y), (xmin, xmax, ymin, ymax) in zip(trajectory, bounds):
        assert xmin <= x <= xmax
        assert ymin <= y <= ymax
    expected = controller.lipm.predict_trajectory(com, vel, trajectory, controller.dt)
    np.testing.assert_allclose(output["predictedComTrajectoryXy"], expected)
