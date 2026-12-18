"""
MK-10 Section 7: Progressive 7-Stage Single-Leg Support Benchmark.
Evaluates both left and right support legs with MPC + Contact-Aware State Estimator + WBC:
  1. Stable double-foot standing
  2. Controlled lateral weight transfer
  3. Unloading the swing foot
  4. Lifting swing foot >= 0.02 m
  5. Maintaining single-leg support for 1.0 s
  6. Maintaining single-leg support for 3.0 s
  7. Returning safely to double-foot standing
Zero artificial root locking or hidden stabilizing forces.
"""

from __future__ import annotations

import time
from typing import Any, Dict, List

import mujoco  # type: ignore
import numpy as np

from backend.controllers.mpc_controller import LipmMpcController
from backend.controllers.state_estimator import ContactAwareStateEstimator
from backend.controllers.wbc_controller import ContactConstrainedWBC
from backend.simulation.mujoco_runner import AuraSimulationRunner


def run_single_leg_support_trials(n_trials: int = 20) -> Dict[str, Any]:
    runner = AuraSimulationRunner()
    assert runner.model is not None and runner.data is not None

    est = ContactAwareStateEstimator()
    mpc = LipmMpcController(horizon=14, dt=0.04)
    wbc = ContactConstrainedWBC()

    l_foot_id = mujoco.mj_name2id(runner.model, mujoco.mjtObj.mjOBJ_BODY, "link_l_foot")
    r_foot_id = mujoco.mj_name2id(runner.model, mujoco.mjtObj.mjOBJ_BODY, "link_r_foot")
    rng = np.random.default_rng(1007)

    success_3s = 0
    success_1s = 0
    return_double_ok = 0
    falls = 0
    max_clearances: List[float] = []
    solve_times_ms: List[float] = []
    failure_reasons: List[str] = []

    dt = 1.0 / 60.0
    N = mpc.horizon

    for trial_idx in range(n_trials):
        support_leg = "left" if (trial_idx % 2 == 0) else "right"
        swing_body_id = r_foot_id if support_leg == "left" else l_foot_id
        runner.reset()
        est.reset()

        # Small randomized initial perturbation for robustness
        if trial_idx > 0:
            for jn in ("j_waist_yaw", "j_l_shoulder_pitch", "j_r_shoulder_pitch"):
                runner.targets[jn] = float(runner.targets[jn] + rng.uniform(-0.04, 0.04))

        # Stage 1: Stable double-foot standing (0.5 s)
        for _ in range(30):
            s = est.estimate(runner.model, runner.data, dt)
            com = np.array(s["groundTruth"]["comPosMjcf"][:2])
            vel = np.array(s["groundTruth"]["comVelMjcf"][:2])
            bounds = [(-0.14, 0.14, -0.10, 0.08)] * N
            out = mpc.solve(com, vel, np.zeros((N, 2)), np.zeros((N, 2)), np.zeros((N, 2)), bounds)
            solve_times_ms.append(out["solveTimeMs"])
            targets = wbc.compute_joint_targets(
                runner, s, (0.0, 0.017), tuple(out["zmpCommandXy"]), support_leg=None, crouch_m=0.020
            )
            runner.set_targets(targets)
            runner.step(dt)

        st_foot_x = float(est.estimate(runner.model, runner.data, dt)["footLocationsMjcf"][support_leg][0])
        st_foot_y = float(est.estimate(runner.model, runner.data, dt)["footLocationsMjcf"][support_leg][1])
        swing_z0 = float(runner.data.xpos[swing_body_id][2])

        # Stage 2 & 3: Controlled lateral weight transfer + unloading swing foot (1.5 s)
        for step in range(90):
            alpha = min(1.0, (step + 1) / 60.0)
            ref_x = alpha * st_foot_x
            ref_y = st_foot_y + 0.017
            s = est.estimate(runner.model, runner.data, dt)
            com = np.array(s["groundTruth"]["comPosMjcf"][:2])
            vel = np.array(s["groundTruth"]["comVelMjcf"][:2])
            com_ref = np.tile([ref_x, ref_y], (N, 1))
            bounds = [(min(-0.02, st_foot_x - 0.045), max(0.02, st_foot_x + 0.045), ref_y - 0.08, ref_y + 0.08)] * N
            out = mpc.solve(com, vel, com_ref, np.zeros((N, 2)), com_ref, bounds)
            solve_times_ms.append(out["solveTimeMs"])
            targets = wbc.compute_joint_targets(
                runner, s, (ref_x, ref_y), tuple(out["zmpCommandXy"]), support_leg=None, crouch_m=0.020
            )
            runner.set_targets(targets)
            runner.step(dt)

        # Stage 4, 5, 6: Lift swing foot >= 0.02 m and hold 3.0 s (180 steps)
        max_clr = 0.0
        fell = False
        held_1s = True
        held_3s = True
        for step in range(180):
            lift = min(0.042, 0.042 * min(1.0, (step + 1) / 24.0))
            s = est.estimate(runner.model, runner.data, dt)
            com = np.array(s["groundTruth"]["comPosMjcf"][:2])
            vel = np.array(s["groundTruth"]["comVelMjcf"][:2])
            ref_xy = np.array([st_foot_x, st_foot_y + 0.017])
            com_ref = np.tile(ref_xy, (N, 1))
            bounds = [(st_foot_x - 0.048, st_foot_x + 0.048, st_foot_y - 0.08, st_foot_y + 0.08)] * N
            out = mpc.solve(com, vel, com_ref, np.zeros((N, 2)), com_ref, bounds)
            solve_times_ms.append(out["solveTimeMs"])
            targets = wbc.compute_joint_targets(
                runner,
                s,
                (st_foot_x, st_foot_y + 0.017),
                tuple(out["zmpCommandXy"]),
                support_leg=support_leg,
                swing_fwd_m=0.0,
                swing_lift_m=lift,
                crouch_m=0.020,
            )
            runner.set_targets(targets)
            runner.step(dt)

            clr = float(runner.data.xpos[swing_body_id][2]) - swing_z0
            max_clr = max(max_clr, clr)
            if runner.get_state_payload(60)["fallDetected"]:
                fell = True
                if step < 60:
                    held_1s = False
                held_3s = False
                failure_reasons.append(f"trial_{trial_idx}_{support_leg}_fell_at_{step/60.0:.2f}s")
                break

        # Stage 7: Return safely to double-foot standing (1.2 s)
        ret_ok = False
        if not fell:
            for step in range(72):
                alpha = min(1.0, (step + 1) / 30.0)
                lift = 0.042 * (1.0 - alpha)
                ref_x = st_foot_x * (1.0 - alpha)
                s = est.estimate(runner.model, runner.data, dt)
                com = np.array(s["groundTruth"]["comPosMjcf"][:2])
                vel = np.array(s["groundTruth"]["comVelMjcf"][:2])
                com_ref = np.tile([ref_x, 0.017], (N, 1))
                bounds = [(-0.14, 0.14, -0.10, 0.08)] * N
                out = mpc.solve(com, vel, com_ref, np.zeros((N, 2)), com_ref, bounds)
                solve_times_ms.append(out["solveTimeMs"])
                targets = wbc.compute_joint_targets(
                    runner,
                    s,
                    (ref_x, 0.017),
                    tuple(out["zmpCommandXy"]),
                    support_leg=(support_leg if lift > 0.005 else None),
                    swing_lift_m=lift,
                    crouch_m=0.020,
                )
                runner.set_targets(targets)
                runner.step(dt)
                if runner.get_state_payload(60)["fallDetected"]:
                    fell = True
                    failure_reasons.append(f"trial_{trial_idx}_{support_leg}_fell_on_return")
                    break
            end_s = est.estimate(runner.model, runner.data, dt)
            if not fell and end_s["footContacts"]["left"] and end_s["footContacts"]["right"]:
                ret_ok = True

        max_clearances.append(max_clr)
        if fell:
            falls += 1
        else:
            if max_clr >= 0.02:
                if held_1s:
                    success_1s += 1
                if held_3s:
                    success_3s += 1
                if ret_ok:
                    return_double_ok += 1
            else:
                failure_reasons.append(f"trial_{trial_idx}_{support_leg}_insufficient_clearance_{max_clr:.4f}m")

    return {
        "mode": "mpc_wbc_single_leg_support_no_root_lock",
        "trials": n_trials,
        "success_1s": success_1s,
        "success_3s": success_3s,
        "return_double_ok": return_double_ok,
        "falls": falls,
        "mean_max_clearance_m": round(float(np.mean(max_clearances)), 4),
        "mean_mpc_solve_ms": round(float(np.mean(solve_times_ms)), 3),
        "failure_reasons": failure_reasons[:10],
    }


if __name__ == "__main__":
    t0 = time.perf_counter()
    print(run_single_leg_support_trials(4))
    print(f"Elapsed: {time.perf_counter() - t0:.2f}s")
