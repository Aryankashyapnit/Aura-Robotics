import math

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")

from backend.controllers.state_estimator import ContactAwareStateEstimator
from backend.simulation.mujoco_runner import AuraSimulationRunner


@pytest.mark.parametrize(
    "yaw, mode",
    [
        (0, "double"),
        (45, "double"),
        (90, "double"),
        (90, "left_single"),
        (45, "right_single"),
        (0, "flight"),
    ],
)
def test_support_bounds_match_flat_foot_contacts(yaw, mode):
    runner = AuraSimulationRunner()
    model, data = runner.model, runner.data
    root = data.joint("root_free").qpos
    half_angle = math.radians(yaw) / 2
    root[3:] = [math.cos(half_angle), 0, 0, math.sin(half_angle)]
    root[2] -= 0.003  # Load all four corners of each flat sole.
    feet = set()
    for side in ("left", "right"):
        foot = model.geom(f"{side[0]}_foot_geom").id
        if mode == "double" or mode == f"{side}_single":
            feet.add(foot)
        else:
            model.geom_contype[foot] = model.geom_conaffinity[foot] = 0
    mujoco.mj_forward(model, data)

    state = ContactAwareStateEstimator().estimate(model, data)
    assert state["supportMode"] == mode
    bounds = state["supportPolygon"]
    if not feet:
        assert all(value == 0 for value in bounds.values())
        assert state["stabilityMarginM"] == -1
        return

    floor = model.geom("floor").id
    points = np.array(
        [
            c.pos[:2]
            for c in data.contact
            if floor in c.geom and feet.intersection(c.geom)
        ]
    )
    assert len(points) == 4 * len(feet)
    for axis, label in enumerate("XY"):
        assert bounds["min" + label] == pytest.approx(
            points[:, axis].min(), abs=0.000051
        )
        assert bounds["max" + label] == pytest.approx(
            points[:, axis].max(), abs=0.000051
        )
