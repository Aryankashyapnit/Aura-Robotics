"""
MK-11 Section 12 & 13: Compliant Contact-Aware Full-Body Manipulation Benchmark.
Uses:
  - ControllerCoordinator (single owner per joint: ID-WBC for lower body, ARM_IK for arm, GRIP_FORCE for fingers)
  - Smooth velocity-limited arm impedance (prevents impulsive arm torques from destabilizing standing)
  - Adaptive bounded grip-force control (mass & friction scaled)
  - >= 0.10m lift, 3.0s hold, and controlled release (zero welds/teleports).
"""

from __future__ import annotations

from typing import Any, Dict, List

import mujoco  # type: ignore
import numpy as np

from backend.controllers.coordinator import ControllerCoordinator
from backend.controllers.inverse_dynamics_wbc import InverseDynamicsWBC
from backend.controllers.mpc_controller import LipmMpcController
from backend.controllers.state_estimator import ContactAwareStateEstimator
from backend.controllers.whole_body_ik import solve_whole_body_ik
from backend.simulation.mujoco_runner import AuraSimulationRunner, NEUTRAL_POSE


def evaluate_physical_grasp_trials(n_trials: int = 20) -> Dict[str, Any]:
    runner = AuraSimulationRunner()
    assert runner.model is not None and runner.data is not None
    rng = np.random.default_rng(1113)

    est = ContactAwareStateEstimator()
    mpc = LipmMpcController(horizon=14, dt=0.04)
    wbc = InverseDynamicsWBC()
    coord = ControllerCoordinator()

    ee_site = mujoco.mj_name2id(runner.model, mujoco.mjtObj.mjOBJ_SITE, "r_hand_ee")
    wb_id = mujoco.mj_name2id(runner.model, mujoco.mjtObj.mjOBJ_BODY, "workbench_table")
    bin_id = mujoco.mj_name2id(runner.model, mujoco.mjtObj.mjOBJ_BODY, "obj_target_bin")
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

    # Position workbench at comfortable chest/waist height (top = 0.87m) clear of legs (y = -0.56)
    if wb_id >= 0:
        runner.model.body_pos[wb_id][1] = -0.56
        runner.model.body_pos[wb_id][2] = 0.50
    if bin_id >= 0:
        runner.model.body_pos[bin_id][1] = -5.0  # move bin away during pure-contact cube grasp benchmark

    reach_ok = 0
    contact_ok = 0
    opposing_ok = 0
    lift_hold_ok = 0
    release_ok = 0
    falls = 0
    ee_errors: List[float] = []
    peak_forces: List[float] = []
    c_force = np.zeros(6, dtype=np.float64)
    dt = 1.0 / 60.0
    N = mpc.horizon

    def _step_compliant(arm_goal: Dict[str, float], cur_arm: Dict[str, float], closure: float) -> None:
        # Smooth compliant arm slewing (max 0.025 rad/tick = 1.5 rad/s)
        for k, v in arm_goal.items():
            if k in cur_arm:
                diff = v - cur_arm[k]
                cur_arm[k] += max(-0.025, min(0.025, diff))
        s = est.estimate(runner.model, runner.data, dt)
        com = np.array(s["groundTruth"]["comPosMjcf"][:2])
        vel = np.array(s["groundTruth"]["comVelMjcf"][:2])
        com_ref = np.tile([0.0, -0.011], (N, 1))
        bounds = [(-0.14, 0.14, -0.11, 0.06)] * N
        out = mpc.solve(com, vel, com_ref, np.zeros((N, 2)), com_ref, bounds)
        wbc_tgt = wbc.compute_targets(runner, s, (0.0, -0.011), tuple(out["zmpCommandXy"]), None, crouch_m=0.0)
        coord.apply_arbitrated_command(
            runner,
            wbc_targets=wbc_tgt,
            arm_ik_targets=cur_arm,
            grip_targets={"j_r_fingers_curl": closure, "j_r_thumb_curl": closure},
        )
        runner.step(dt)

    for _ in range(n_trials):
        runner.reset()
        est.reset()
        coord.reset()

        mass_kg = float(rng.uniform(0.25, 0.60))
        fric = float(rng.uniform(1.0, 1.5))
        if cube_id >= 0:
            runner.model.body_mass[cube_id] = mass_kg
        if cube_geom >= 0:
            runner.model.geom_friction[cube_geom, 0] = fric
        if cube_jnt >= 0:
            qadr = int(runner.model.jnt_qposadr[cube_jnt])
            runner.data.qpos[qadr + 0] = float(rng.uniform(-0.25, -0.16))
            runner.data.qpos[qadr + 1] = float(rng.uniform(-0.40, -0.35))
            runner.data.qpos[qadr + 2] = 0.915
        mujoco.mj_forward(runner.model, runner.data)

        cube_pos = runner.data.xpos[cube_id].copy()
        pre_grasp = cube_pos + np.array([0.0, 0.0, 0.12])
        grasp_pt = cube_pos + np.array([0.0, 0.0, 0.01])

        cur_arm = dict(NEUTRAL_POSE)
        # 1) Compliant pre-grasp
        arm_goal, _ = solve_whole_body_ik(runner.model, runner.data, ee_site, pre_grasp, NEUTRAL_POSE, allow_crouch=False)
        for _ in range(45):
            _step_compliant(arm_goal, cur_arm, -0.35)

        # 2) Descend to grasp with sag compensation
        sag = np.zeros(3, dtype=np.float64)
        arm_goal, _ = solve_whole_body_ik(runner.model, runner.data, ee_site, grasp_pt, arm_goal, allow_crouch=False)
        for step in range(55):
            if step in (18, 36):
                sag = np.clip(sag + 0.50 * (grasp_pt - runner.data.site_xpos[ee_site]), -0.16, 0.16)
                arm_goal, _ = solve_whole_body_ik(runner.model, runner.data, ee_site, grasp_pt + sag, arm_goal, max_iters=25, allow_crouch=False)
            _step_compliant(arm_goal, cur_arm, -0.35)

        ee_err = float(np.linalg.norm(grasp_pt - runner.data.site_xpos[ee_site]))
        ee_errors.append(ee_err)
        if ee_err < 0.06:
            reach_ok += 1

        # 3) Adaptive bounded grip-force closure
        f_req = max(24.0, (2.6 * mass_kg * 9.81) / (2.0 * max(0.5, fric)))
        f_max = max(55.0, f_req * 2.0)
        closure = 0.0
        had_l, had_r = False, False
        peak_f = 0.0
        for _ in range(60):
            fl, fr = 0.0, 0.0
            for ci in range(int(runner.data.ncon)):
                con = runner.data.contact[ci]
                g1, g2 = int(con.geom1), int(con.geom2)
                if (g1 == cube_geom and g2 in f_geoms) or (g2 == cube_geom and g1 in f_geoms):
                    mujoco.mj_contactForce(runner.model, runner.data, ci, c_force)
                    fl += abs(float(c_force[0]))
                    had_l = True
                elif (g1 == cube_geom and g2 in t_geoms) or (g2 == cube_geom and g1 in t_geoms):
                    mujoco.mj_contactForce(runner.model, runner.data, ci, c_force)
                    fr += abs(float(c_force[0]))
                    had_r = True
            peak_f = max(peak_f, min(fl, fr))
            if min(fl, fr) < f_req:
                closure = min(0.78, closure + 0.020)
            elif max(fl, fr) > f_max:
                closure = max(0.0, closure - 0.010)
            _step_compliant(arm_goal, cur_arm, closure)

        if had_l or had_r:
            contact_ok += 1
        if had_l and had_r:
            opposing_ok += 1
        peak_forces.append(peak_f)

        # 4) Smooth lift >= 0.10 m and hold 3.0 s with active tactile grip-force maintenance
        z_before = float(runner.data.xpos[cube_id][2])
        lift_pt = cube_pos + np.array([0.0, 0.0, 0.18])
        lift_goal, _ = solve_whole_body_ik(runner.model, runner.data, ee_site, lift_pt + sag, arm_goal, allow_crouch=False)
        for _ in range(210):
            fl, fr = 0.0, 0.0
            for ci in range(int(runner.data.ncon)):
                con = runner.data.contact[ci]
                g1, g2 = int(con.geom1), int(con.geom2)
                if (g1 == cube_geom and g2 in f_geoms) or (g2 == cube_geom and g1 in f_geoms):
                    mujoco.mj_contactForce(runner.model, runner.data, ci, c_force)
                    fl += abs(float(c_force[0]))
                elif (g1 == cube_geom and g2 in t_geoms) or (g2 == cube_geom and g1 in t_geoms):
                    mujoco.mj_contactForce(runner.model, runner.data, ci, c_force)
                    fr += abs(float(c_force[0]))
            if min(fl, fr) < f_req:
                closure = min(0.78, closure + 0.015)
            elif max(fl, fr) > f_max:
                closure = max(0.0, closure - 0.008)
            _step_compliant(lift_goal, cur_arm, closure)
        z_after = float(runner.data.xpos[cube_id][2])

        fell = bool(runner.get_state_payload(60)["fallDetected"])
        if fell:
            falls += 1
        elif (z_after - z_before) >= 0.10:
            lift_hold_ok += 1

        # 5) Controlled release
        for _ in range(30):
            _step_compliant(lift_goal, cur_arm, -0.35)
        if not fell and float(runner.data.xpos[cube_id][2]) < z_after - 0.03:
            release_ok += 1

    return {
        "mode": "mk11_compliant_id_wbc_full_body_pure_contact",
        "trials": n_trials,
        "reach_successes": reach_ok,
        "contact_established": contact_ok,
        "opposing_contacts": opposing_ok,
        "lift_and_hold_3s_successes": lift_hold_ok,
        "release_successes": release_ok,
        "falls": falls,
        "mean_ee_error_m": round(float(np.mean(ee_errors)), 4),
        "mean_opposing_contact_n": round(float(np.mean(peak_forces)), 2),
    }


if __name__ == "__main__":
    print(evaluate_physical_grasp_trials(5))
