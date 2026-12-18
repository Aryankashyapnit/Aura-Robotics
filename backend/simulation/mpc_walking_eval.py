"""
MK-11 Section 10: Progressive Controlled Stepping Curriculum.
Uses ContactAwareLocomotionFSM + quintic swing trajectory + LipmMpcController +
InverseDynamicsWBC + ControllerCoordinator on clear floor space.
Evaluates Stage 2 (1 forward step 0.03-0.05 m) and stops progression if it fails.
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


def run_controlled_step_trial(step_length_m: float = 0.04, swing_height_m: float = 0.042) -> Dict[str, Any]:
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
    r_foot_id = mujoco.mj_name2id(runner.model, mujoco.mjtObj.mjOBJ_BODY, "link_r_foot")

    runner.reset()
    est.reset()
    coord.reset()
    fsm.reset()
    fsm.stance_leg = "left"

    dt = 1.0 / 60.0
    N = mpc.horizon
    y0 = float(runner.data.xpos[pelvis_id][1])
    rf_y0 = float(runner.data.xpos[r_foot_id][1])

    fell = False
    step_started = False
    returned_double = False
    double_hold_s = 0.0
    ctrl_ms: List[float] = []
    failure_reason = "none"

    for step_idx in range(360):  # up to 6.0 s
        t0 = time.perf_counter()
        s = est.estimate(runner.model, runner.data, dt)
        f_state = fsm.step(s, dt, want_step=(step_idx >= 12 and not step_started), hold_sls_s=0.0)
        phase = f_state["state"]

        if phase in ("SWING", "PRE_LANDING"):
            step_started = True
        if step_started and phase in ("DOUBLE_SUPPORT", "DOUBLE_SUPPORT_RECOVERY"):
            returned_double = True
            double_hold_s += dt

        com = np.array(s["groundTruth"]["comPosMjcf"][:2])
        vel = np.array(s["groundTruth"]["comVelMjcf"][:2])
        st_x = 0.072

        if phase in ("DOUBLE_SUPPORT", "DOUBLE_SUPPORT_RECOVERY"):
            rx = 0.0
            ry = -0.011 - (0.5 * step_length_m if returned_double else 0.0)
            bounds = [(-0.14, 0.14, ry - 0.09, ry + 0.08)] * N
            sup_arg = None
            sw_fwd, sw_lift = (step_length_m if returned_double else 0.0), 0.0
        elif phase in ("WEIGHT_TRANSFER", "SWING_FOOT_UNLOAD"):
            alpha = min(1.0, fsm.state_elapsed_s / 0.80)
            rx = alpha * st_x
            ry = -0.011
            bounds = [(-0.02, st_x + 0.045, -0.11, 0.06)] * N
            sup_arg = None
            sw_fwd, sw_lift = 0.0, 0.0
        elif phase in ("TOE_OFF", "SWING"):
            rx = st_x
            ry = -0.011
            bounds = [(st_x - 0.046, st_x + 0.046, -0.11, 0.06)] * N
            sup_arg = "left"
            tau = min(1.0, fsm.state_elapsed_s / 0.38) if phase == "SWING" else 0.05
            sw_fwd, sw_lift = compute_swing_foot_target(tau, step_length_m, swing_height_m, "SWING")
        elif phase == "PRE_LANDING":
            rx = st_x
            ry = -0.011
            bounds = [(st_x - 0.046, st_x + 0.046, -0.11, 0.06)] * N
            sup_arg = "left"
            tau = min(1.0, fsm.state_elapsed_s / 0.25)
            sw_fwd, sw_lift = compute_swing_foot_target(tau, step_length_m, swing_height_m, "PRE_LANDING")
        else:  # TOUCHDOWN, IMPACT_SETTLING, LOAD_TRANSFER
            alpha = min(1.0, fsm.state_elapsed_s / 0.45) if phase == "LOAD_TRANSFER" else 0.0
            rx = st_x * (1.0 - alpha)
            ry = -0.011 - 0.5 * step_length_m * alpha
            bounds = [(-0.14, 0.14, ry - 0.09, ry + 0.08)] * N
            sup_arg = None
            sw_fwd, sw_lift = step_length_m, 0.0

        com_ref = np.tile([rx, ry], (N, 1))
        out = mpc.solve(com, vel, com_ref, np.zeros((N, 2)), com_ref, bounds)
        wbc_tgt = wbc.compute_targets(runner, s, (rx, ry), tuple(out["zmpCommandXy"]), sup_arg, sw_fwd, sw_lift, 0.015, phase)
        coord.apply_arbitrated_command(runner, wbc_targets=wbc_tgt)
        ctrl_ms.append((time.perf_counter() - t0) * 1000.0)

        runner.step(dt)
        if runner.get_state_payload(60)["fallDetected"]:
            fell = True
            failure_reason = f"fell_in_{phase}_at_{runner.sim_time:.2f}s"
            break
        if returned_double and double_hold_s >= 1.0:
            break

    disp_fwd = round(y0 - float(runner.data.xpos[pelvis_id][1]), 4)
    foot_fwd = round(rf_y0 - float(runner.data.xpos[r_foot_id][1]), 4)
    end_s = est.estimate(runner.model, runner.data, dt)
    success = (not fell) and returned_double and foot_fwd >= 0.015 and end_s["footContacts"]["left"] and end_s["footContacts"]["right"]

    return {
        "mode": "mk11_controlled_step",
        "success": success,
        "fell": fell,
        "failure_reason": failure_reason,
        "pelvis_forward_m": disp_fwd,
        "swing_foot_forward_m": foot_fwd,
        "returned_double": returned_double,
        "end_contacts": end_s["footContacts"],
        "ctrl_latency_mean_ms": round(float(np.mean(ctrl_ms)), 3),
    }


if __name__ == "__main__":
    print(run_controlled_step_trial(0.04, 0.042))
