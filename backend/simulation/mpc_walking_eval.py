"""
MK-12 Section 5, 6 & 7: Unified Locomotion Controller & Progressive Continuous Walking.
Uses the exact unified stack:
  State Estimator -> LIPM -> MPC -> Contact-Aware FSM -> Quintic Swing ->
  Dynamics-Informed WBC -> Landing Impedance -> Controller Coordinator.
Evaluates single steps (0.04m, 0.08m, 0.10m), 2 alternating steps, 5 alternating steps,
0.5m, 1.0m, 2.0m walking, stopping, and turning.
"""

from __future__ import annotations

import time
from typing import Any, Dict, List

import mujoco  # type: ignore
import numpy as np

from backend.controllers.coordinator import ControllerCoordinator
from backend.controllers.inverse_dynamics_wbc import InverseDynamicsWBC
from backend.controllers.locomotion_fsm import ContactAwareLocomotionFSM
from backend.controllers.mpc_controller import LipmMpcController
from backend.controllers.state_estimator import ContactAwareStateEstimator
from backend.controllers.swing_trajectory import compute_swing_foot_target
from backend.simulation.mujoco_runner import AuraSimulationRunner


def run_controlled_step_trial(
    step_length_m: float = 0.04,
    swing_height_m: float = 0.042,
    n_target_steps: int = 1,
    target_distance_m: float = 0.0,
    cmd_yaw_rate: float = 0.0,
    max_sim_s: float = 12.0,
    seed: int = -1,
) -> Dict[str, Any]:
    runner = AuraSimulationRunner()
    assert runner.model is not None and runner.data is not None

    wb_id = mujoco.mj_name2id(runner.model, mujoco.mjtObj.mjOBJ_BODY, "workbench_table")
    if wb_id >= 0:
        runner.model.body_pos[wb_id][1] = -5.0

    est = ContactAwareStateEstimator()
    mpc = LipmMpcController(horizon=14, dt=0.04)
    wbc = InverseDynamicsWBC()
    coord = ControllerCoordinator()
    fsm = ContactAwareLocomotionFSM()

    pelvis_id = mujoco.mj_name2id(runner.model, mujoco.mjtObj.mjOBJ_BODY, "link_pelvis")
    l_foot_id = mujoco.mj_name2id(runner.model, mujoco.mjtObj.mjOBJ_BODY, "link_l_foot")
    r_foot_id = mujoco.mj_name2id(runner.model, mujoco.mjtObj.mjOBJ_BODY, "link_r_foot")

    runner.reset()
    est.reset()
    coord.reset()
    fsm.reset()
    fsm.stance_leg = "left"
    if seed >= 0:
        rng = np.random.default_rng(seed)
        for jn in ("j_waist_yaw", "j_l_shoulder_pitch", "j_r_shoulder_pitch"):
            runner.targets[jn] = float(runner.targets[jn] + rng.uniform(-0.03, 0.03))

    dt = 1.0 / 60.0
    N = mpc.horizon
    y0 = float(runner.data.xpos[pelvis_id][1])
    lf_y0 = float(runner.data.xpos[l_foot_id][1])
    rf_y0 = float(runner.data.xpos[r_foot_id][1])

    fell = False
    steps_completed = 0
    step_in_progress = False
    double_hold_s = 0.0
    ctrl_ms: List[float] = []
    failure_reason = "none"
    alternating_legs: List[str] = []

    l_prog_m = 0.0
    r_prog_m = 0.0

    max_ticks = int(max_sim_s / dt)
    for step_idx in range(max_ticks):
        t0 = time.perf_counter()
        s = est.estimate(runner.model, runner.data, dt)
        com = np.array(s["groundTruth"]["comPosMjcf"][:2])
        vel = np.array(s["groundTruth"]["comVelMjcf"][:2])
        mid_x = 0.5 * (float(s["footLocationsMjcf"]["left"][0]) + float(s["footLocationsMjcf"]["right"][0]))
        mid_y = 0.5 * (float(s["footLocationsMjcf"]["left"][1]) + float(s["footLocationsMjcf"]["right"][1])) + 0.017
        grf = s["groundReactionForcesN"]
        centered_double = (
            abs(float(com[0]) - mid_x) < 0.055
            and abs(float(vel[0])) < 0.085
            and min(float(grf["left"]), float(grf["right"])) > 90.0
        )

        disp_now = y0 - float(runner.data.xpos[pelvis_id][1])
        need_more = (
            (steps_completed < n_target_steps)
            if target_distance_m <= 0.0
            else (disp_now < target_distance_m)
        )
        can_start_step = (step_idx >= 12) and need_more and (
            fsm.state != "DOUBLE_SUPPORT" or steps_completed == 0 or centered_double
        )
        f_state = fsm.step(s, dt, want_step=can_start_step, hold_sls_s=0.0)
        phase = f_state["state"]

        if phase in ("WEIGHT_TRANSFER", "SWING", "PRE_LANDING"):
            step_in_progress = True
        if step_in_progress and phase == "DOUBLE_SUPPORT":
            steps_completed += 1
            step_in_progress = False
            alternating_legs.append(fsm.stance_leg)
            if fsm.stance_leg == "left":
                r_prog_m += step_length_m
            else:
                l_prog_m += step_length_m
            fsm.stance_leg = "right" if fsm.stance_leg == "left" else "left"

        if not need_more and phase == "DOUBLE_SUPPORT":
            double_hold_s += dt
        else:
            double_hold_s = 0.0

        st_leg = fsm.stance_leg
        st_foot_x = float(s["footLocationsMjcf"][st_leg][0])
        st_x = mid_x + 0.71 * (st_foot_x - mid_x)
        st_foot_y = float(s["footLocationsMjcf"][st_leg][1])

        # Adaptive step length reduction if stability margin is tight
        margin = float(s["stabilityMarginM"])
        eff_step_len = step_length_m * (0.75 if margin < 0.015 else 1.0)

        if phase == "DOUBLE_SUPPORT":
            rx, ry = mid_x, mid_y
            bounds = [(mid_x - 0.14, mid_x + 0.14, ry - 0.09, ry + 0.08)] * N
            sup_arg = None
            sw_fwd, sw_lift = 0.0, 0.0
        elif phase == "DOUBLE_SUPPORT_RECOVERY":
            alpha = min(1.0, fsm.state_elapsed_s / 0.35)
            rx, ry = mid_x, mid_y
            bounds = [(mid_x - 0.14, mid_x + 0.14, ry - 0.09, ry + 0.08)] * N
            sup_arg = st_leg if alpha < 0.8 else None
            sw_fwd, sw_lift = eff_step_len * (1.0 - alpha), 0.0
        elif phase in ("WEIGHT_TRANSFER", "SWING_FOOT_UNLOAD"):
            alpha = min(1.0, fsm.state_elapsed_s / 0.75)
            rx, ry = mid_x + alpha * (st_x - mid_x), st_foot_y + 0.017
            bounds = [(min(mid_x - 0.02, st_x - 0.045), max(mid_x + 0.02, st_x + 0.045), ry - 0.09, ry + 0.08)] * N
            sup_arg = None
            sw_fwd, sw_lift = 0.0, 0.0
        elif phase in ("TOE_OFF", "SWING"):
            rx, ry = st_x, st_foot_y + 0.017
            bounds = [(st_x - 0.046, st_x + 0.046, ry - 0.09, ry + 0.08)] * N
            sup_arg = st_leg
            tau = min(1.0, fsm.state_elapsed_s / 0.36) if phase == "SWING" else 0.05
            sw_fwd, sw_lift = compute_swing_foot_target(tau, eff_step_len, swing_height_m, "SWING")
        elif phase == "PRE_LANDING":
            rx, ry = st_x, st_foot_y + 0.017
            bounds = [(st_x - 0.046, st_x + 0.046, ry - 0.09, ry + 0.08)] * N
            sup_arg = st_leg
            tau = min(1.0, fsm.state_elapsed_s / 0.24)
            sw_fwd, sw_lift = compute_swing_foot_target(tau, eff_step_len, swing_height_m, "PRE_LANDING")
        else:  # TOUCHDOWN, IMPACT_SETTLING, LOAD_TRANSFER
            dual_now = bool(f_state["debouncedContacts"]["left"] and f_state["debouncedContacts"]["right"])
            alpha = min(1.0, fsm.state_elapsed_s / 0.65) if (phase == "LOAD_TRANSFER" and dual_now) else 0.0
            rx = st_x * (1.0 - alpha) + mid_x * alpha
            ry = (st_foot_y + 0.017) * (1.0 - alpha) + mid_y * alpha
            bounds = [(mid_x - 0.14, mid_x + 0.14, ry - 0.09, ry + 0.08)] * N
            sup_arg = None if (phase == "LOAD_TRANSFER" and alpha > 0.50) else st_leg
            sw_fwd, sw_lift = eff_step_len, 0.0

        com_ref = np.tile([rx, ry], (N, 1))
        out = mpc.solve(com, vel, com_ref, np.zeros((N, 2)), com_ref, bounds)
        wbc_tgt = wbc.compute_targets(runner, s, (rx, ry), tuple(out["zmpCommandXy"]), sup_arg, sw_fwd, sw_lift, 0.015, phase)
        if abs(cmd_yaw_rate) > 1e-3 and sup_arg is not None:
            sw = "r" if sup_arg == "left" else "l"
            wbc_tgt[f"j_{sw}_hip_yaw"] = max(-0.22, min(0.22, cmd_yaw_rate * 0.25))

        coord.apply_arbitrated_command(runner, wbc_targets=wbc_tgt)
        ctrl_ms.append((time.perf_counter() - t0) * 1000.0)

        runner.step(dt)
        if runner.get_state_payload(60)["fallDetected"]:
            fell = True
            failure_reason = f"fell_in_{phase}_at_{runner.sim_time:.2f}s"
            break
        if not need_more and double_hold_s >= 0.80:
            break

    disp_fwd = round(y0 - float(runner.data.xpos[pelvis_id][1]), 4)
    l_foot_fwd = round(lf_y0 - float(runner.data.xpos[l_foot_id][1]), 4)
    r_foot_fwd = round(rf_y0 - float(runner.data.xpos[r_foot_id][1]), 4)
    swing_foot_fwd = round(max(l_foot_fwd, r_foot_fwd), 4)
    end_s = est.estimate(runner.model, runner.data, dt)
    success = (
        (not fell)
        and steps_completed >= n_target_steps
        and (target_distance_m <= 0.0 or disp_fwd >= target_distance_m * 0.90)
        and swing_foot_fwd >= 0.015
        and end_s["footContacts"]["left"]
        and end_s["footContacts"]["right"]
    )

    return {
        "mode": "mk12_unified_locomotion",
        "success": success,
        "fell": fell,
        "failure_reason": failure_reason,
        "steps_completed": steps_completed,
        "alternating_legs": alternating_legs,
        "pelvis_forward_m": disp_fwd,
        "swing_foot_forward_m": swing_foot_fwd,
        "l_foot_forward_m": l_foot_fwd,
        "r_foot_forward_m": r_foot_fwd,
        "returned_double": bool(end_s["footContacts"]["left"] and end_s["footContacts"]["right"]),
        "end_contacts": end_s["footContacts"],
        "ctrl_latency_mean_ms": round(float(np.mean(ctrl_ms)), 3),
        "ctrl_latency_p95_ms": round(float(np.percentile(ctrl_ms, 95)), 3),
    }


if __name__ == "__main__":
    print("1_step_0.04:", run_controlled_step_trial(0.04, 0.042, n_target_steps=1, max_sim_s=6.0))
    print("2_alt_steps:", run_controlled_step_trial(0.04, 0.042, n_target_steps=2, max_sim_s=10.0))
