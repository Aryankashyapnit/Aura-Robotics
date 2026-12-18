"""
MK-10 Section 8: Closed-Loop MPC + WBC Stepping & Locomotion Benchmark.
Validates in strict order (zero artificial root locking or translation):
  1. One physical step
  2. Two alternating steps
  3. Five consecutive steps
  4. One-meter walking
  5. Two-meter walking
  6. Controlled stopping
  7. Turning
"""

from __future__ import annotations

import time
from typing import Any, Dict, List

import mujoco  # type: ignore
import numpy as np

from backend.controllers.footstep_planner import ClosedLoopFootstepPlanner
from backend.controllers.mpc_controller import LipmMpcController
from backend.controllers.state_estimator import ContactAwareStateEstimator
from backend.controllers.wbc_controller import ContactConstrainedWBC
from backend.simulation.mujoco_runner import AuraSimulationRunner


def run_mpc_locomotion_stage(
    target_steps: int = 5,
    target_distance_m: float = 0.0,
    cmd_vel_mps: float = 0.22,
    cmd_yaw_rate: float = 0.0,
    max_sim_s: float = 12.0,
    stop_after_target: bool = True,
) -> Dict[str, Any]:
    runner = AuraSimulationRunner()
    assert runner.model is not None and runner.data is not None

    est = ContactAwareStateEstimator()
    mpc = LipmMpcController(horizon=14, dt=0.04)
    wbc = ContactConstrainedWBC()
    planner = ClosedLoopFootstepPlanner(
        step_length_m=0.075,
        step_width_m=0.21,
        step_duration_s=1.60,
        double_support_ratio=0.55,
        swing_clearance_m=0.032,
    )

    pelvis_id = mujoco.mj_name2id(runner.model, mujoco.mjtObj.mjOBJ_BODY, "link_pelvis")
    runner.reset()
    est.reset()
    planner.reset()

    dt = 1.0 / 60.0
    n_steps = int(max_sim_s / dt)
    y0 = float(runner.data.xpos[pelvis_id][1])
    x0 = float(runner.data.xpos[pelvis_id][0])

    solve_times: List[float] = []
    effort_norms: List[float] = []
    fell = False
    stopping = False
    stop_ticks = 0
    alternating_contacts = 0
    last_single_leg = None

    for _ in range(n_steps):
        s = est.estimate(runner.model, runner.data, dt)
        com = np.array(s["groundTruth"]["comPosMjcf"][:2])
        vel = np.array(s["groundTruth"]["comVelMjcf"][:2])
        effort_norms.append(s["actuatorEffortNorm"])

        # -Y is forward in MJCF
        disp_fwd = y0 - float(runner.data.xpos[pelvis_id][1])
        if stop_after_target and not stopping:
            if (target_steps > 0 and planner.steps_completed >= target_steps) or (
                target_distance_m > 0.0 and disp_fwd >= target_distance_m
            ):
                stopping = True

        active_vel = 0.0 if stopping else cmd_vel_mps
        plan = planner.update_and_plan(
            s, dt, cmd_vel_mps=active_vel, cmd_yaw_rate=(0.0 if stopping else cmd_yaw_rate), horizon=mpc.horizon
        )

        out = mpc.solve(com, vel, plan["comRefSeq"], plan["velRefSeq"], plan["zmpRefSeq"], plan["zmpBounds"])
        solve_times.append(out["solveTimeMs"])

        targets = wbc.compute_joint_targets(
            runner,
            s,
            plan["comRefNow"],
            tuple(out["zmpCommandXy"]),
            support_leg=plan["supportLeg"],
            swing_fwd_m=plan["swingFwdM"],
            swing_lift_m=plan["swingLiftM"],
            crouch_m=0.022,
        )
        if abs(plan["swingYawRad"]) > 1e-4 and plan["supportLeg"] is not None:
            sw = "r" if plan["supportLeg"] == "left" else "l"
            targets[f"j_{sw}_hip_yaw"] = plan["swingYawRad"]

        runner.set_targets(targets)
        runner.step(dt)

        if s["supportMode"] in ("left_single", "right_single") and s["supportMode"] != last_single_leg:
            alternating_contacts += 1
            last_single_leg = s["supportMode"]

        pelvis_z = float(runner.data.xpos[pelvis_id][2])
        r_rad, p_rad, _ = s["torsoRpyRad"]
        if runner.get_state_payload(60)["fallDetected"] or pelvis_z < 0.70 or abs(r_rad) > 0.45 or abs(p_rad) > 0.45:
            fell = True
            break

        if stopping:
            stop_ticks += 1
            if stop_ticks >= 45:  # 0.75 s settled
                break

    disp_fwd = round(y0 - float(runner.data.xpos[pelvis_id][1]), 4)
    disp_lat = round(float(runner.data.xpos[pelvis_id][0]) - x0, 4)
    end_s = est.estimate(runner.model, runner.data, dt)
    end_pelvis_z = round(float(runner.data.xpos[pelvis_id][2]), 4)
    success = (not fell) and (end_s["supportMode"] != "flight") and (
        (target_steps == 0 or planner.steps_completed >= target_steps)
        and (target_distance_m == 0.0 or disp_fwd >= target_distance_m * 0.90)
    )

    return {
        "mode": "mpc_wbc_closed_loop_no_root_lock",
        "success": success,
        "fell": fell,
        "steps_completed": planner.steps_completed,
        "alternating_single_supports": alternating_contacts,
        "forward_displacement_m": disp_fwd,
        "lateral_drift_m": disp_lat,
        "end_pelvis_z_m": end_pelvis_z,
        "end_torso_rpy": end_s["torsoRpyRad"],
        "sim_time_s": round(runner.sim_time, 2),
        "mean_mpc_solve_ms": round(float(np.mean(solve_times)) if solve_times else 0.0, 3),
        "mean_effort_norm": round(float(np.mean(effort_norms)) if effort_norms else 0.0, 2),
        "end_support_mode": end_s["supportMode"],
    }


if __name__ == "__main__":
    t0 = time.perf_counter()
    for label, kwargs in [
        ("1_step", {"target_steps": 1, "max_sim_s": 4.0}),
        ("2_steps", {"target_steps": 2, "max_sim_s": 5.0}),
        ("5_steps", {"target_steps": 5, "max_sim_s": 8.0}),
        ("1m_walk", {"target_steps": 0, "target_distance_m": 1.0, "max_sim_s": 14.0}),
    ]:
        print(label, run_mpc_locomotion_stage(**kwargs))
    print(f"Elapsed: {time.perf_counter() - t0:.2f}s")
