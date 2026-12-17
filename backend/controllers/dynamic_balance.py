"""
MK-08 Phase 3: Dynamic Balance Controller & Capture-Point Stability Analysis.
Computes from live MuJoCo physics:
  - Center of Mass (COM)
  - Center of Pressure (COP) from actual foot contact forces
  - Divergent Component of Motion / Capture Point (x_cp = x_com + v_com / omega0)
  - Support Polygon bounds and Static vs Dynamic Stability flags
"""

from __future__ import annotations

import math
from typing import Any, Dict

import mujoco  # type: ignore
import numpy as np


def compute_dynamic_balance_metrics(model: Any, data: Any) -> Dict[str, Any]:
    pelvis_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "link_pelvis")
    l_geom = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "l_foot_geom")
    r_geom = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "r_foot_geom")

    com = data.subtree_com[pelvis_id].copy() if pelvis_id >= 0 else np.array([0.0, 0.0, 0.95])
    # Pelvis COM linear velocity approximation
    com_vel = data.qvel[0:3].copy()
    z_com = max(0.35, float(com[2]))
    omega0 = math.sqrt(9.81 / z_com)
    capture_xy = [float(com[0] + com_vel[0] / omega0), float(com[1] + com_vel[1] / omega0)]

    # Center of Pressure (COP) from actual MuJoCo foot contacts
    c_force = np.zeros(6, dtype=np.float64)
    total_fn = 0.0
    cop_acc = np.zeros(2, dtype=np.float64)
    l_force = 0.0
    r_force = 0.0

    for ci in range(int(data.ncon)):
        con = data.contact[ci]
        is_l = con.geom1 == l_geom or con.geom2 == l_geom
        is_r = con.geom1 == r_geom or con.geom2 == r_geom
        if not (is_l or is_r):
            continue
        mujoco.mj_contactForce(model, data, ci, c_force)
        fn = abs(float(c_force[0]))
        total_fn += fn
        cop_acc += fn * con.pos[:2]
        if is_l:
            l_force += fn
        if is_r:
            r_force += fn

    cop_xy = (cop_acc / total_fn).tolist() if total_fn > 1.0 else [float(com[0]), float(com[1])]

    # Support polygon from active foot geom bounding boxes
    active_centers = []
    if l_force > 1.0 and l_geom >= 0:
        active_centers.append(data.geom_xpos[l_geom][:2])
    if r_force > 1.0 and r_geom >= 0:
        active_centers.append(data.geom_xpos[r_geom][:2])

    if active_centers:
        xs = [float(p[0]) for p in active_centers]
        ys = [float(p[1]) for p in active_centers]
        min_x, max_x = min(xs) - 0.056, max(xs) + 0.056
        min_y, max_y = min(ys) - 0.138, max(ys) + 0.082
        static_stable = (min_x <= com[0] <= max_x) and (min_y <= com[1] <= max_y)
        dynamic_stable = (min_x <= capture_xy[0] <= max_x) and (min_y <= capture_xy[1] <= max_y)
    else:
        static_stable = False
        dynamic_stable = False

    return {
        "comMjcf": [round(float(v), 4) for v in com],
        "copXy": [round(float(v), 4) for v in cop_xy],
        "capturePointXy": [round(float(v), 4) for v in capture_xy],
        "footForcesN": {"left": round(l_force, 2), "right": round(r_force, 2)},
        "staticStable": static_stable,
        "dynamicStable": dynamic_stable,
        "needsStepRecovery": (not dynamic_stable) and total_fn > 10.0,
    }
