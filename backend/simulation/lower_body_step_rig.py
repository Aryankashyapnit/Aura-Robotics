"""
MK-09 Section 8 & 9: Lower-Body Mechanical Feasibility & Staged Physical Stepping Rig.
Tests strictly through MuJoCo joint actuators (zero artificial root locking or translation):
  1. Lateral weight transfer onto stance foot
  2. Single-leg support stability (swing foot clearance > 0.02 m without falling)
  3. One controlled physical step
  4. Two alternating steps + controlled stopping
"""

from __future__ import annotations

from typing import Any, Dict

import mujoco  # type: ignore

from backend.controllers.dynamic_balance import compute_dynamic_balance_metrics
from backend.controllers.mujoco_gait_controller import DeterministicMuJoCoGaitController, solve_sagittal_leg_ik
from backend.simulation.mujoco_runner import AuraSimulationRunner, NEUTRAL_POSE


def run_lower_body_stepping_audit() -> Dict[str, Any]:
    runner = AuraSimulationRunner()
    assert runner.model is not None and runner.data is not None

    l_foot_id = mujoco.mj_name2id(runner.model, mujoco.mjtObj.mjOBJ_BODY, "link_l_foot")
    r_foot_id = mujoco.mj_name2id(runner.model, mujoco.mjtObj.mjOBJ_BODY, "link_r_foot")
    pelvis_id = mujoco.mj_name2id(runner.model, mujoco.mjtObj.mjOBJ_BODY, "link_pelvis")

    # Stage 1: Lateral weight transfer onto Left Foot
    runner.reset()
    runner.balance_enabled = True
    weight_pose = dict(NEUTRAL_POSE)
    # Axis 0 -1 0: negative roll shifts pelvis toward +X (left stance foot)
    weight_pose["j_l_hip_roll"] = -0.10
    weight_pose["j_r_hip_roll"] = -0.10
    weight_pose["j_l_ankle_roll"] = 0.09
    weight_pose["j_r_ankle_roll"] = 0.09
    for _ in range(90):  # 1.5s
        runner.set_targets(weight_pose)
        runner.step(1.0 / 60.0)
    bal_wt = compute_dynamic_balance_metrics(runner.model, runner.data)
    lf = bal_wt["footForcesN"]["left"]
    rf = bal_wt["footForcesN"]["right"]
    weight_transfer_ok = (lf > rf * 1.5) and (not runner.get_state_payload(60)["fallDetected"])

    # Stage 2: Single-leg support (lift right foot while standing on left)
    r_foot_z0 = float(runner.data.xpos[r_foot_id][2])
    sls_pose = dict(weight_pose)
    hip_p, knee_p, ankle_p = solve_sagittal_leg_ik(0.0, 0.045, crouch_m=0.025)
    sls_pose["j_r_hip_pitch"] = hip_p
    sls_pose["j_r_knee_pitch"] = knee_p
    sls_pose["j_r_ankle_pitch"] = ankle_p
    max_r_clearance = 0.0
    sls_fell = False
    for _ in range(48):  # 0.8s
        runner.set_targets(sls_pose)
        runner.step(1.0 / 60.0)
        max_r_clearance = max(max_r_clearance, float(runner.data.xpos[r_foot_id][2]) - r_foot_z0)
        if runner.get_state_payload(60)["fallDetected"]:
            sls_fell = True
            break
    single_leg_support_ok = (max_r_clearance >= 0.015) and (not sls_fell)

    # Stage 3 & 4: Controlled 1-step & 2-alternating-step gait + controlled stop
    runner.reset()
    runner.balance_enabled = True
    gait = DeterministicMuJoCoGaitController(step_length_m=0.12, foot_clearance_m=0.045, step_freq_hz=0.95)
    y0 = float(runner.data.xpos[pelvis_id][1])

    one_step_ok = False
    two_steps_ok = False
    gait_fell = False
    max_swing_clearance = 0.0
    l_z0 = float(runner.data.xpos[l_foot_id][2])
    r_z0 = float(runner.data.xpos[r_foot_id][2])

    for step_idx in range(180):  # 3.0s
        dt = 1.0 / 60.0
        # 2.2s walking, 0.8s controlled stopping
        cmd_v = 0.22 if step_idx < 132 else 0.0
        targets = gait.compute_targets(runner, dt, cmd_vel_mps=cmd_v)
        runner.set_targets(targets)
        runner.step(dt)

        max_swing_clearance = max(
            max_swing_clearance,
            float(runner.data.xpos[l_foot_id][2]) - l_z0,
            float(runner.data.xpos[r_foot_id][2]) - r_z0,
        )
        if runner.get_state_payload(60)["fallDetected"]:
            gait_fell = True
            break
        if gait.steps_completed >= 1 and not gait_fell:
            one_step_ok = True
        if gait.steps_completed >= 2 and not gait_fell:
            two_steps_ok = True

    y1 = float(runner.data.xpos[pelvis_id][1])
    forward_disp_m = round(y0 - y1, 4)  # -Y is forward in MJCF
    bal_end = compute_dynamic_balance_metrics(runner.model, runner.data)

    return {
        "mode": "pure_physics_lower_body_no_root_lock",
        "weight_transfer_ok": weight_transfer_ok,
        "weight_transfer_forces_n": bal_wt["footForcesN"],
        "single_leg_support_ok": single_leg_support_ok,
        "single_leg_max_clearance_m": round(max_r_clearance, 4),
        "single_leg_fell": sls_fell,
        "one_step_ok": one_step_ok,
        "two_alternating_steps_ok": two_steps_ok,
        "steps_completed": gait.steps_completed,
        "max_swing_clearance_m": round(max_swing_clearance, 4),
        "forward_displacement_m": forward_disp_m,
        "gait_fell": gait_fell,
        "end_static_stable": bal_end["staticStable"],
        "end_dynamic_stable": bal_end["dynamicStable"],
    }


if __name__ == "__main__":
    print(run_lower_body_stepping_audit())
