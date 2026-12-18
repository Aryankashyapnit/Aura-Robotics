"""
MK-11 Section 5: Complete Single-Leg Support & Return-to-Double-Support Benchmark.
Uses:
  - ContactAwareLocomotionFSM (12-state contact FSM with hysteresis & debounce)
  - Smooth quintic swing-foot descent
  - LipmMpcController + InverseDynamicsWBC + ControllerCoordinator
  - Clear floor space (workbench moved out of locomotion workspace)
Acceptance target: >= 18/20 complete sequences (3s SLS + controlled landing + 2s double support).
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


def run_single_leg_support_trials(n_trials: int = 20) -> Dict[str, Any]:
    runner = AuraSimulationRunner()
    assert runner.model is not None and runner.data is not None

    # Move workbench clear of locomotion floor so falls cannot be masked
    wb_id = mujoco.mj_name2id(runner.model, mujoco.mjtObj.mjOBJ_BODY, "workbench_table")
    if wb_id >= 0:
        runner.model.body_pos[wb_id][1] = -5.0

    est = ContactAwareStateEstimator()
    mpc = LipmMpcController(horizon=14, dt=0.04)
    wbc = InverseDynamicsWBC()
    coord = ControllerCoordinator()
    fsm = ContactAwareLocomotionFSM()

    l_foot_id = mujoco.mj_name2id(runner.model, mujoco.mjtObj.mjOBJ_BODY, "link_l_foot")
    r_foot_id = mujoco.mj_name2id(runner.model, mujoco.mjtObj.mjOBJ_BODY, "link_r_foot")
    rng = np.random.default_rng(1105)

    sls_3s_ok = 0
    return_double_ok = 0
    complete_ok = 0
    falls = 0
    max_clearances: List[float] = []
    ctrl_times_ms: List[float] = []
    failure_reasons: List[str] = []

    dt = 1.0 / 60.0
    N = mpc.horizon

    for trial_idx in range(n_trials):
        support_leg = "left" if (trial_idx % 2 == 0) else "right"
        swing_body_id = r_foot_id if support_leg == "left" else l_foot_id

        runner.reset()
        est.reset()
        coord.reset()
        fsm.reset()
        fsm.stance_leg = support_leg  # type: ignore[assignment]

        if trial_idx > 0:
            for jn in ("j_waist_yaw", "j_l_shoulder_pitch", "j_r_shoulder_pitch"):
                runner.targets[jn] = float(runner.targets[jn] + rng.uniform(-0.03, 0.03))

        st_foot_x = 0.074 if support_leg == "left" else -0.074
        st_foot_y = -0.028
        swing_z0 = float(runner.data.xpos[swing_body_id][2])

        max_clr = 0.0
        sls_duration_s = 0.0
        double_hold_s = 0.0
        fell = False
        returned = False

        # Run up to 8.5s per trial: settle (0.2s) + transfer (0.8s) + SLS (3.1s) + return (1.2s) + double hold (2.2s)
        for step_idx in range(510):
            t_ctrl0 = time.perf_counter()
            s = est.estimate(runner.model, runner.data, dt)
            f_state = fsm.step(s, dt, want_step=(step_idx >= 12 and not returned), hold_sls_s=3.05)
            phase = f_state["state"]

            com = np.array(s["groundTruth"]["comPosMjcf"][:2])
            vel = np.array(s["groundTruth"]["comVelMjcf"][:2])

            # Smooth reference & support-polygon bounds per FSM state
            if phase in ("DOUBLE_SUPPORT", "DOUBLE_SUPPORT_RECOVERY"):
                ref_x = 0.0
                bounds = [(-0.14, 0.14, -0.11, 0.06)] * N
                sup_arg = None
                sw_lift = 0.0
                if returned:
                    double_hold_s += dt
            elif phase in ("WEIGHT_TRANSFER", "SWING_FOOT_UNLOAD"):
                alpha = min(1.0, fsm.state_elapsed_s / 0.85)
                ref_x = alpha * st_foot_x
                bounds = [(min(-0.02, st_foot_x - 0.045), max(0.02, st_foot_x + 0.045), -0.11, 0.06)] * N
                sup_arg = None
                sw_lift = 0.0
            elif phase in ("TOE_OFF", "SINGLE_SUPPORT"):
                ref_x = st_foot_x
                bounds = [(st_foot_x - 0.046, st_foot_x + 0.046, -0.11, 0.06)] * N
                sup_arg = support_leg
                tau = min(1.0, fsm.state_elapsed_s / 0.40) if phase == "SINGLE_SUPPORT" else 0.15
                _, sw_lift = compute_swing_foot_target(tau, 0.0, 0.053, "SINGLE_SUPPORT")
                sls_duration_s += dt
            elif phase == "PRE_LANDING":
                ref_x = st_foot_x
                bounds = [(st_foot_x - 0.046, st_foot_x + 0.046, -0.11, 0.06)] * N
                sup_arg = support_leg
                tau = min(1.0, fsm.state_elapsed_s / 0.25)
                _, sw_lift = compute_swing_foot_target(tau, 0.0, 0.053, "PRE_LANDING")
            else:  # TOUCHDOWN, IMPACT_SETTLING, LOAD_TRANSFER
                returned = True
                dual_now = bool(f_state["debouncedContacts"]["left"] and f_state["debouncedContacts"]["right"])
                alpha = min(1.0, fsm.state_elapsed_s / 0.65) if (phase == "LOAD_TRANSFER" and dual_now) else 0.0
                ref_x = st_foot_x * (1.0 - alpha)
                bounds = [(-0.14, 0.14, -0.11, 0.06)] * N
                # Bumpless transfer: keep swing-leg counterweight until load transfer is >50% complete
                sup_arg = None if (phase == "LOAD_TRANSFER" and alpha > 0.50) else support_leg
                sw_lift = 0.0

            ref_y = st_foot_y + 0.017  # -0.011 m neutral sagittal COM
            com_ref = np.tile([ref_x, ref_y], (N, 1))
            out = mpc.solve(com, vel, com_ref, np.zeros((N, 2)), com_ref, bounds)
            wbc_tgt = wbc.compute_targets(
                runner,
                s,
                (ref_x, ref_y),
                tuple(out["zmpCommandXy"]),
                support_leg=sup_arg,
                swing_fwd_m=0.0,
                swing_lift_m=sw_lift,
                crouch_m=0.015,
                phase=phase,
            )
            coord.apply_arbitrated_command(runner, wbc_targets=wbc_tgt)
            ctrl_times_ms.append((time.perf_counter() - t_ctrl0) * 1000.0)

            runner.step(dt)
            clr = float(runner.data.xpos[swing_body_id][2]) - swing_z0
            max_clr = max(max_clr, clr)

            if runner.get_state_payload(60)["fallDetected"]:
                fell = True
                failure_reasons.append(f"trial_{trial_idx}_{support_leg}_fell_in_{phase}_at_{runner.sim_time:.2f}s")
                break

            if double_hold_s >= 2.05:
                break

        end_s = est.estimate(runner.model, runner.data, dt)
        dual_contact = bool(end_s["footContacts"]["left"] and end_s["footContacts"]["right"])
        max_clearances.append(max_clr)

        if fell:
            falls += 1
        else:
            if sls_duration_s >= 3.0 and max_clr >= 0.02:
                sls_3s_ok += 1
            if dual_contact and double_hold_s >= 2.0:
                return_double_ok += 1
            if sls_duration_s >= 3.0 and max_clr >= 0.02 and dual_contact and double_hold_s >= 2.0:
                complete_ok += 1
            else:
                failure_reasons.append(
                    f"trial_{trial_idx}_{support_leg}_incomplete_sls={sls_duration_s:.2f}s_clr={max_clr:.3f}_dual={dual_contact}_hold={double_hold_s:.2f}s"
                )

    return {
        "mode": "mk11_fsm_id_wbc_mpc_sls_and_return",
        "trials": n_trials,
        "sls_3s_ok": sls_3s_ok,
        "return_double_ok": return_double_ok,
        "complete_ok": complete_ok,
        "falls": falls,
        "mean_max_clearance_m": round(float(np.mean(max_clearances)), 4),
        "ctrl_latency_mean_ms": round(float(np.mean(ctrl_times_ms)), 3),
        "ctrl_latency_p95_ms": round(float(np.percentile(ctrl_times_ms, 95)), 3),
        "ctrl_latency_max_ms": round(float(np.max(ctrl_times_ms)), 3),
        "failure_reasons": failure_reasons[:8],
    }


if __name__ == "__main__":
    t0 = time.perf_counter()
    print(run_single_leg_support_trials(4))
    print(f"Elapsed: {time.perf_counter() - t0:.2f}s")
