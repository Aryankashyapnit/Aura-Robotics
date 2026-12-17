"""
MK-09: Physical Contact-Based Grasping & Lifting Evaluation in Full-Body MuJoCo Humanoid.
Tests pre-grasp opening, whole-body IK approach, opposing-pad contact detection,
bounded tactile grip-force closure, and physical lifting without teleportation or welds.
"""

from __future__ import annotations

from typing import Any, Dict, List

import mujoco  # type: ignore
import numpy as np

from backend.controllers.whole_body_ik import solve_whole_body_ik
from backend.simulation.mujoco_runner import AuraSimulationRunner, NEUTRAL_POSE


def evaluate_physical_grasp_trials(n_trials: int = 20) -> Dict[str, Any]:
    runner = AuraSimulationRunner()
    assert runner.model is not None and runner.data is not None
    rng = np.random.default_rng(707)

    ee_site = mujoco.mj_name2id(runner.model, mujoco.mjtObj.mjOBJ_SITE, "r_hand_ee")
    cube_id = mujoco.mj_name2id(runner.model, mujoco.mjtObj.mjOBJ_BODY, "obj_red_cube")
    cube_geom = mujoco.mj_name2id(runner.model, mujoco.mjtObj.mjOBJ_GEOM, "red_cube_geom")
    cube_jnt = mujoco.mj_name2id(runner.model, mujoco.mjtObj.mjOBJ_JOINT, "cube_free")
    f_geoms = {
        mujoco.mj_name2id(runner.model, mujoco.mjtObj.mjOBJ_GEOM, "r_fingers_geom"),
        mujoco.mj_name2id(runner.model, mujoco.mjtObj.mjOBJ_GEOM, "r_fingers_pad_geom"),
    }
    t_geoms = {
        mujoco.mj_name2id(runner.model, mujoco.mjtObj.mjOBJ_GEOM, "r_thumb_geom"),
        mujoco.mj_name2id(runner.model, mujoco.mjtObj.mjOBJ_GEOM, "r_thumb_pad_geom"),
    }

    reach_ok = 0
    contact_ok = 0
    opposing_ok = 0
    lift_ok = 0
    falls = 0
    ee_errors: List[float] = []
    c_force = np.zeros(6, dtype=np.float64)

    for _ in range(n_trials):
        runner.reset()
        runner.balance_enabled = True

        # Randomize object mass [0.25, 0.70] kg, friction [0.9, 1.4], and position on workbench
        if cube_id >= 0:
            runner.model.body_mass[cube_id] = float(rng.uniform(0.25, 0.70))
        if cube_geom >= 0:
            runner.model.geom_friction[cube_geom, 0] = float(rng.uniform(0.9, 1.4))
        if cube_jnt >= 0:
            qadr = int(runner.model.jnt_qposadr[cube_jnt])
            runner.data.qpos[qadr + 0] = float(rng.uniform(-0.26, -0.14))
            runner.data.qpos[qadr + 1] = float(rng.uniform(-0.46, -0.38))
            runner.data.qpos[qadr + 2] = 0.785
        mujoco.mj_forward(runner.model, runner.data)

        cube_pos = runner.data.xpos[cube_id].copy()
        pre_grasp = cube_pos + np.array([0.0, 0.0, 0.12])
        grasp_pt = cube_pos + np.array([0.0, 0.0, 0.01])

        # 1) Pre-grasp reach with open fingers
        q_goal, _ = solve_whole_body_ik(runner.model, runner.data, ee_site, pre_grasp, NEUTRAL_POSE, allow_crouch=True)
        q_goal["j_r_fingers_curl"] = -0.35
        q_goal["j_r_thumb_curl"] = -0.35
        for _ in range(45):
            runner.set_targets(q_goal)
            runner.step(1.0 / 60.0)

        # 2) Descend to grasp + sag compensation
        q_goal, _ = solve_whole_body_ik(runner.model, runner.data, ee_site, grasp_pt, q_goal, allow_crouch=True)
        q_goal["j_r_fingers_curl"] = -0.35
        q_goal["j_r_thumb_curl"] = -0.35
        for step in range(60):
            if step in (20, 40):
                res = grasp_pt - runner.data.site_xpos[ee_site]
                q_goal, _ = solve_whole_body_ik(
                    runner.model, runner.data, ee_site, grasp_pt + 0.65 * res, q_goal, max_iters=25, allow_crouch=True
                )
                q_goal["j_r_fingers_curl"] = -0.35
                q_goal["j_r_thumb_curl"] = -0.35
            runner.set_targets(q_goal)
            runner.step(1.0 / 60.0)

        ee_err = float(np.linalg.norm(grasp_pt - runner.data.site_xpos[ee_site]))
        ee_errors.append(ee_err)
        if ee_err < 0.08:
            reach_ok += 1

        # 3) Close articulated opposing fingers with bounded tactile grip-force control
        closure = 0.0
        had_left = False
        had_right = False
        for _ in range(50):
            fl = 0.0
            fr = 0.0
            for ci in range(int(runner.data.ncon)):
                con = runner.data.contact[ci]
                g1, g2 = int(con.geom1), int(con.geom2)
                if (g1 == cube_geom and g2 in f_geoms) or (g2 == cube_geom and g1 in f_geoms):
                    mujoco.mj_contactForce(runner.model, runner.data, ci, c_force)
                    fl += float(np.linalg.norm(c_force[:3]))
                    had_left = True
                elif (g1 == cube_geom and g2 in t_geoms) or (g2 == cube_geom and g1 in t_geoms):
                    mujoco.mj_contactForce(runner.model, runner.data, ci, c_force)
                    fr += float(np.linalg.norm(c_force[:3]))
                    had_right = True
            if min(fl, fr) < 26.0:
                closure = min(0.78, closure + 0.025)
            q_goal["j_r_fingers_curl"] = closure
            q_goal["j_r_thumb_curl"] = closure
            runner.set_targets(q_goal)
            runner.step(1.0 / 60.0)

        if had_left or had_right:
            contact_ok += 1
        if had_left and had_right:
            opposing_ok += 1

        # 4) Attempt physical lift without invisible teleportation
        cube_z_before = float(runner.data.xpos[cube_id][2])
        lift_pt = cube_pos + np.array([0.0, 0.0, 0.18])
        q_goal, _ = solve_whole_body_ik(runner.model, runner.data, ee_site, lift_pt, q_goal, allow_crouch=True)
        q_goal["j_r_fingers_curl"] = closure
        q_goal["j_r_thumb_curl"] = closure
        for _ in range(55):
            runner.set_targets(q_goal)
            runner.step(1.0 / 60.0)

        cube_z_after = float(runner.data.xpos[cube_id][2])
        if cube_z_after - cube_z_before > 0.04:
            lift_ok += 1
        if runner.get_state_payload(60)["fallDetected"]:
            falls += 1

    return {
        "mode": "pure_contact_grasping_no_teleport",
        "trials": n_trials,
        "reach_successes": reach_ok,
        "contact_established": contact_ok,
        "opposing_contacts": opposing_ok,
        "lift_successes": lift_ok,
        "falls": falls,
        "mean_ee_error_m": round(float(np.mean(ee_errors)), 4),
    }
