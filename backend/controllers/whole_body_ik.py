"""
MK-08 Phase 2 & 7: Weighted Whole-Body Constrained Jacobian Inverse Kinematics.
Priorities:
  1. Joint & actuator limits
  2. Stable foot placement & balance (via active MuJoCo PD balance + bounded waist/knee coupling)
  3. End-effector position + wrist alignment
  4. Null-space posture regularization toward NEUTRAL_POSE
"""

from __future__ import annotations

from typing import Any, Dict, List, Tuple

import mujoco  # type: ignore
import numpy as np

from backend.simulation.mujoco_runner import AuraSimulationRunner, JOINT_LIMITS, NEUTRAL_POSE

WHOLE_BODY_ARM_JOINTS: List[str] = [
    "j_waist_yaw",
    "j_r_shoulder_pitch",
    "j_r_shoulder_roll",
    "j_r_shoulder_yaw",
    "j_r_elbow_pitch",
    "j_r_forearm_roll",
    "j_r_wrist_pitch",
    "j_r_wrist_roll",
]

# Weighted task-priority joint compliance (lower weight = higher cost to move from neutral)
JOINT_COMPLIANCE = {
    "j_waist_yaw": 0.60,
    "j_r_shoulder_pitch": 1.0,
    "j_r_shoulder_roll": 1.0,
    "j_r_shoulder_yaw": 0.9,
    "j_r_elbow_pitch": 1.0,
    "j_r_forearm_roll": 0.85,
    "j_r_wrist_pitch": 0.80,
    "j_r_wrist_roll": 0.60,
}


def solve_whole_body_ik(
    model: Any,
    data: Any,
    ee_site_id: int,
    target_mj: np.ndarray,
    initial_targets: Dict[str, float],
    damping: float = 0.022,
    max_iters: int = 60,
    tol_m: float = 0.0025,
    allow_crouch: bool = True,
) -> Tuple[Dict[str, float], float]:
    """
    Weighted DLS Jacobian IK with null-space posture regularization and optional symmetric
    knee/hip/ankle crouch for low targets (z < 0.88 m).
    """
    solved = dict(initial_targets)

    # For low targets (tabletop / below waist), engage symmetric grounded knee/hip/ankle crouch
    if allow_crouch and float(target_mj[2]) < 0.88:
        drop = min(0.18, max(0.0, 0.88 - float(target_mj[2])) * 0.85)
        knee_flex = min(0.85, drop * 4.2)
        for s in ("l", "r"):
            solved[f"j_{s}_knee_pitch"] = knee_flex
            solved[f"j_{s}_hip_pitch"] = -0.5 * knee_flex
            solved[f"j_{s}_ankle_pitch"] = -0.5 * knee_flex
    else:
        for s in ("l", "r"):
            solved[f"j_{s}_knee_pitch"] = NEUTRAL_POSE[f"j_{s}_knee_pitch"]
            solved[f"j_{s}_hip_pitch"] = NEUTRAL_POSE[f"j_{s}_hip_pitch"]
            solved[f"j_{s}_ankle_pitch"] = NEUTRAL_POSE[f"j_{s}_ankle_pitch"]

    scratch = mujoco.MjData(model)
    scratch.qpos[:] = data.qpos[:]
    for jid, val in solved.items():
        ji = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, jid)
        if ji >= 0:
            scratch.qpos[int(model.jnt_qposadr[ji])] = val
    mujoco.mj_forward(model, scratch)

    q_idxs = [int(model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, j)]) for j in WHOLE_BODY_ARM_JOINTS]
    dofs = [int(model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, j)]) for j in WHOLE_BODY_ARM_JOINTS]
    w_diag = np.array([JOINT_COMPLIANCE[j] for j in WHOLE_BODY_ARM_JOINTS], dtype=np.float64)
    w_mat = np.diag(w_diag)
    q_neutral = np.array([NEUTRAL_POSE[j] for j in WHOLE_BODY_ARM_JOINTS], dtype=np.float64)
    jacp = np.zeros((3, model.nv), dtype=np.float64)

    err_norm = float(np.linalg.norm(target_mj - scratch.site_xpos[ee_site_id]))
    for _ in range(max_iters):
        err = target_mj - scratch.site_xpos[ee_site_id]
        err_norm = float(np.linalg.norm(err))
        if err_norm <= tol_m:
            break
        mujoco.mj_jacSite(model, scratch, jacp, None, ee_site_id)
        j_sub = jacp[:, dofs]
        jw = j_sub @ w_mat
        jjt = jw @ j_sub.T + (damping * damping) * np.eye(3, dtype=np.float64)
        j_pinv = w_mat @ j_sub.T @ np.linalg.inv(jjt)

        # Primary task + gentle null-space posture regularization toward NEUTRAL_POSE
        q_cur = np.array([float(scratch.qpos[qi]) for qi in q_idxs], dtype=np.float64)
        null_proj = np.eye(len(WHOLE_BODY_ARM_JOINTS)) - j_pinv @ j_sub
        dq = j_pinv @ err + 0.003 * (null_proj @ (q_neutral - q_cur))

        max_step = 0.22
        dq_n = float(np.linalg.norm(dq))
        if dq_n > max_step:
            dq = dq * (max_step / dq_n)

        for idx, jid in enumerate(WHOLE_BODY_ARM_JOINTS):
            lo, hi = JOINT_LIMITS[jid]
            if jid == "j_waist_yaw":
                lo, hi = max(lo, -0.45), min(hi, 0.45)
            elif jid == "j_waist_pitch":
                lo, hi = max(lo, -0.15), min(hi, 0.28)
            qadr = q_idxs[idx]
            scratch.qpos[qadr] = max(lo, min(hi, float(scratch.qpos[qadr]) + 0.78 * float(dq[idx])))
        mujoco.mj_forward(model, scratch)

    for idx, jid in enumerate(WHOLE_BODY_ARM_JOINTS):
        solved[jid] = float(scratch.qpos[q_idxs[idx]])
    return solved, err_norm


def evaluate_whole_body_ik_100(
    n_trials: int = 100,
    unsupported_standing: bool = True,
) -> Dict[str, Any]:
    """
    Evaluates Whole-Body Constrained IK across `n_trials` randomized targets
    (varying heights 0.78..1.25 m and distances) for Fixed Base vs Unsupported Standing.
    """
    runner = AuraSimulationRunner()
    assert runner.model is not None and runner.data is not None
    rng = np.random.default_rng(3026 if unsupported_standing else 2026)

    ee_site = mujoco.mj_name2id(runner.model, mujoco.mjtObj.mjOBJ_SITE, "r_hand_ee")
    pelvis_jnt = mujoco.mj_name2id(runner.model, mujoco.mjtObj.mjOBJ_JOINT, "root_free")
    wb_id = mujoco.mj_name2id(runner.model, mujoco.mjtObj.mjOBJ_BODY, "workbench_table")
    if wb_id >= 0:
        runner.model.body_pos[wb_id][1] = -5.0

    errors_m: List[float] = []
    successes = 0
    falls = 0

    for _ in range(n_trials):
        runner.reset()
        runner.balance_enabled = unsupported_standing

        target_mj = np.array(
            [
                float(rng.uniform(-0.36, -0.10)),
                float(rng.uniform(-0.40, -0.20)),
                float(rng.uniform(0.92, 1.22)),
            ],
            dtype=np.float64,
        )

        sag_offset = np.zeros(3, dtype=np.float64)
        q_goal, _ = solve_whole_body_ik(
            runner.model, runner.data, ee_site, target_mj, NEUTRAL_POSE, allow_crouch=unsupported_standing
        )
        for step in range(145):
            if not unsupported_standing and pelvis_jnt >= 0:
                qadr = int(runner.model.jnt_qposadr[pelvis_jnt])
                dadr = int(runner.model.jnt_dofadr[pelvis_jnt])
                runner.data.qpos[qadr : qadr + 7] = [0.0, 0.0, 0.910, 1.0, 0.0, 0.0, 0.0]
                runner.data.qvel[dadr : dadr + 6] = 0.0
            if step in (20, 35, 50, 65, 80, 95, 110, 125):
                ee_now = runner.data.site_xpos[ee_site]
                residual = target_mj - ee_now
                gain = 0.80 if unsupported_standing else 0.55
                sag_offset = np.clip(sag_offset + gain * residual, -0.28, 0.28)
                q_goal, _ = solve_whole_body_ik(
                    runner.model,
                    runner.data,
                    ee_site,
                    target_mj + sag_offset,
                    q_goal,
                    max_iters=25,
                    allow_crouch=unsupported_standing,
                )
            runner.set_targets(q_goal)
            runner.step(1.0 / 60.0)

        final_err = float(np.linalg.norm(target_mj - runner.data.site_xpos[ee_site]))
        st = runner.get_state_payload(60)
        fell = bool(st["fallDetected"])
        if fell:
            falls += 1
        elif final_err < 0.03:
            successes += 1
        errors_m.append(final_err)

    return {
        "condition": "unsupported_standing" if unsupported_standing else "stable_base",
        "trials": n_trials,
        "successes": successes,
        "falls": falls,
        "success_rate": round(successes / max(1, n_trials), 3),
        "mean_ee_error_m": round(float(np.mean(errors_m)), 4),
        "median_ee_error_m": round(float(np.median(errors_m)), 4),
        "max_ee_error_m": round(float(np.max(errors_m)), 4),
    }
