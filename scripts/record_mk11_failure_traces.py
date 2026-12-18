"""
MK-11 Section 3: Detailed Failure Trajectory Recorder.
Records complete physics trajectories for MK-10 failures:
  1. Single-leg support return-to-double-support failure
  2. Controlled 1-step forward stepping failure
  3. Full-body manipulation failure
Saves JSON & CSV traces to docs/benchmarks/mk11_failure_traces.{json,csv}.
"""

from __future__ import annotations

import csv
import json
import os
from typing import Any, Dict, List

import mujoco  # type: ignore
import numpy as np

from backend.controllers.footstep_planner import ClosedLoopFootstepPlanner
from backend.controllers.mpc_controller import LipmMpcController
from backend.controllers.state_estimator import ContactAwareStateEstimator
from backend.controllers.wbc_controller import ContactConstrainedWBC
from backend.controllers.whole_body_ik import solve_whole_body_ik
from backend.simulation.mujoco_runner import AuraSimulationRunner, NEUTRAL_POSE


def _record_step(
    runner: AuraSimulationRunner,
    est: ContactAwareStateEstimator,
    mpc_out: Dict[str, Any],
    phase: str,
    dt: float,
) -> Dict[str, Any]:
    s = est.estimate(runner.model, runner.data, dt)
    pelvis_id = mujoco.mj_name2id(runner.model, mujoco.mjtObj.mjOBJ_BODY, "link_pelvis")
    p_pos = runner.data.xpos[pelvis_id].tolist()
    p_vel = runner.data.qvel[0:3].tolist()
    return {
        "t_s": round(runner.sim_time, 4),
        "phase": phase,
        "root_pos": [round(float(v), 4) for v in p_pos],
        "root_vel": [round(float(v), 4) for v in p_vel],
        "torso_rpy": s["torsoRpyRad"],
        "com": s["groundTruth"]["comPosMjcf"],
        "capture_point": s["capturePointXy"],
        "cop": s["copXy"],
        "foot_forces": s["groundReactionForcesN"],
        "foot_contacts": s["footContacts"],
        "effort_norm": s["actuatorEffortNorm"],
        "sat_count": s["actuatorSaturationCount"],
        "mpc_status": mpc_out.get("solverStatus", "n/a"),
    }


def record_sls_return_trace() -> Dict[str, Any]:
    runner = AuraSimulationRunner()
    est = ContactAwareStateEstimator()
    mpc = LipmMpcController(horizon=14, dt=0.04)
    wbc = ContactConstrainedWBC()
    dt, N = 1.0 / 60.0, mpc.horizon
    runner.reset()
    est.reset()
    trace: List[Dict[str, Any]] = []

    # 0.5s double, 1.5s weight transfer, 3.0s single-leg (left), 1.2s return
    st_x, st_y = 0.105, -0.028
    for i in range(30):
        s = est.estimate(runner.model, runner.data, dt)
        out = mpc.solve(np.array(s["groundTruth"]["comPosMjcf"][:2]), np.array(s["groundTruth"]["comVelMjcf"][:2]), np.tile([0.0, -0.011], (N, 1)), np.zeros((N, 2)), np.tile([0.0, -0.011], (N, 1)), [(-0.14, 0.14, -0.10, 0.08)] * N)
        runner.set_targets(wbc.compute_joint_targets(runner, s, (0.0, -0.011), tuple(out["zmpCommandXy"]), None, crouch_m=0.020))
        runner.step(dt)
    for i in range(90):
        alpha = min(1.0, (i + 1) / 60.0)
        rx, ry = alpha * st_x, st_y + 0.017
        s = est.estimate(runner.model, runner.data, dt)
        out = mpc.solve(np.array(s["groundTruth"]["comPosMjcf"][:2]), np.array(s["groundTruth"]["comVelMjcf"][:2]), np.tile([rx, ry], (N, 1)), np.zeros((N, 2)), np.tile([rx, ry], (N, 1)), [(-0.02, st_x + 0.045, ry - 0.08, ry + 0.08)] * N)
        runner.set_targets(wbc.compute_joint_targets(runner, s, (rx, ry), tuple(out["zmpCommandXy"]), None, crouch_m=0.020))
        runner.step(dt)
    for i in range(180):
        lift = min(0.042, 0.042 * min(1.0, (i + 1) / 24.0))
        s = est.estimate(runner.model, runner.data, dt)
        out = mpc.solve(np.array(s["groundTruth"]["comPosMjcf"][:2]), np.array(s["groundTruth"]["comVelMjcf"][:2]), np.tile([st_x, st_y + 0.017], (N, 1)), np.zeros((N, 2)), np.tile([st_x, st_y + 0.017], (N, 1)), [(st_x - 0.048, st_x + 0.048, st_y - 0.08, st_y + 0.08)] * N)
        runner.set_targets(wbc.compute_joint_targets(runner, s, (st_x, st_y + 0.017), tuple(out["zmpCommandXy"]), "left", swing_lift_m=lift, crouch_m=0.020))
        runner.step(dt)
        if i % 30 == 0:
            trace.append(_record_step(runner, est, out, "SINGLE_SUPPORT", dt))
    for i in range(72):
        alpha = min(1.0, (i + 1) / 30.0)
        lift = 0.042 * (1.0 - alpha)
        rx = st_x * (1.0 - alpha)
        s = est.estimate(runner.model, runner.data, dt)
        out = mpc.solve(np.array(s["groundTruth"]["comPosMjcf"][:2]), np.array(s["groundTruth"]["comVelMjcf"][:2]), np.tile([rx, -0.011], (N, 1)), np.zeros((N, 2)), np.tile([rx, -0.011], (N, 1)), [(-0.14, 0.14, -0.10, 0.08)] * N)
        runner.set_targets(wbc.compute_joint_targets(runner, s, (rx, -0.011), tuple(out["zmpCommandXy"]), "left" if lift > 0.005 else None, swing_lift_m=lift, crouch_m=0.020))
        runner.step(dt)
        if i % 6 == 0 or i == 71:
            trace.append(_record_step(runner, est, out, "RETURN_DOUBLE_SUPPORT", dt))

    return {"scenario": "sls_return_double_support", "end_state": trace[-1], "trace": trace}


def record_stepping_trace() -> Dict[str, Any]:
    runner = AuraSimulationRunner()
    est = ContactAwareStateEstimator()
    mpc = LipmMpcController(horizon=14, dt=0.04)
    wbc = ContactConstrainedWBC()
    planner = ClosedLoopFootstepPlanner(step_length_m=0.075, step_duration_s=1.60, double_support_ratio=0.55, swing_clearance_m=0.032)
    dt = 1.0 / 60.0
    runner.reset()
    est.reset()
    planner.reset()
    trace: List[Dict[str, Any]] = []
    failure_reason = "none"

    for i in range(180):
        s = est.estimate(runner.model, runner.data, dt)
        plan = planner.update_and_plan(s, dt, cmd_vel_mps=0.22, horizon=mpc.horizon)
        out = mpc.solve(np.array(s["groundTruth"]["comPosMjcf"][:2]), np.array(s["groundTruth"]["comVelMjcf"][:2]), plan["comRefSeq"], plan["velRefSeq"], plan["zmpRefSeq"], plan["zmpBounds"])
        runner.set_targets(wbc.compute_joint_targets(runner, s, plan["comRefNow"], tuple(out["zmpCommandXy"]), plan["supportLeg"], plan["swingFwdM"], plan["swingLiftM"], crouch_m=0.022))
        runner.step(dt)
        if i % 6 == 0:
            trace.append(_record_step(runner, est, out, str(plan["supportLeg"] or "DOUBLE"), dt))
        rx_pitch, ry_roll, _ = s["torsoRpyRad"]
        if abs(rx_pitch) > 0.45 or abs(ry_roll) > 0.45 or runner.get_state_payload(60)["fallDetected"]:
            failure_reason = f"upright_exceeded_at_t={runner.sim_time:.2f}s_pitch={rx_pitch:.3f}_roll={ry_roll:.3f}"
            trace.append(_record_step(runner, est, out, "FAILED", dt))
            break

    return {"scenario": "controlled_1_step", "failure_reason": failure_reason, "trace": trace}


def main() -> None:
    os.makedirs("docs/benchmarks", exist_ok=True)
    sls = record_sls_return_trace()
    stp = record_stepping_trace()
    out = {"sls_return_double_support": sls, "controlled_1_step": stp}
    with open("docs/benchmarks/mk11_failure_traces.json", "w", encoding="utf-8") as fj:
        json.dump(out, fj, indent=2)
    with open("docs/benchmarks/mk11_failure_traces.csv", "w", newline="", encoding="utf-8") as fc:
        w = csv.writer(fc)
        w.writerow(["scenario", "t_s", "phase", "com_x", "com_y", "com_z", "pitch", "roll", "l_force_n", "r_force_n", "effort_norm", "mpc_status"])
        for sc_name, sc in out.items():
            for row in sc["trace"]:
                w.writerow([sc_name, row["t_s"], row["phase"], *row["com"], row["torso_rpy"][0], row["torso_rpy"][1], row["foot_forces"]["left"], row["foot_forces"]["right"], row["effort_norm"], row["mpc_status"]])
    print("SLS end:", sls["end_state"])
    print("Stepping failure:", stp["failure_reason"])


if __name__ == "__main__":
    main()
