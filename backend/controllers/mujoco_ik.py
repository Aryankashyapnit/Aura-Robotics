"""
MK-07 Phase 6: Precision MuJoCo Damped Least Squares (DLS) Jacobian Inverse Kinematics.
Solves full kinematic convergence on a scratch MjData via mj_forward before commanding
smooth actuator targets, with singularity damping, joint-limit clamping, and
separate evaluation for Stable Base vs Unsupported Standing.
"""

from __future__ import annotations

from typing import Any, Dict, List, Optional, Tuple

import mujoco  # type: ignore
import numpy as np

from backend.simulation.mujoco_runner import AuraSimulationRunner, JOINT_LIMITS, NEUTRAL_POSE

RIGHT_ARM_IK_JOINTS: List[str] = [
    "j_waist_yaw",
    "j_r_shoulder_pitch",
    "j_r_shoulder_roll",
    "j_r_shoulder_yaw",
    "j_r_elbow_pitch",
    "j_r_forearm_roll",
    "j_r_wrist_pitch",
]


def check_target_reachability_mj(
    target_mj: np.ndarray, shoulder_mj: Optional[np.ndarray] = None
) -> Tuple[bool, float]:
    """Checks whether a MuJoCo-frame target lies within the right arm+waist reach envelope."""
    sh = shoulder_mj if shoulder_mj is not None else np.array([-0.225, 0.0, 1.40], dtype=np.float64)
    dist = float(np.linalg.norm(target_mj - sh))
    reachable = 0.12 <= dist <= 0.68 and float(target_mj[2]) >= 0.70
    return reachable, dist


def solve_mujoco_dls_ik(
    model: Any,
    data: Any,
    ee_site_id: int,
    target_mj: np.ndarray,
    initial_targets: Dict[str, float],
    arm_joints: List[str] = RIGHT_ARM_IK_JOINTS,
    damping: float = 0.035,
    max_iters: int = 45,
    tol_m: float = 0.004,
) -> Tuple[Dict[str, float], float]:
    """
    Converges a MuJoCo Damped Least Squares Jacobian IK solution on a scratch MjData:
      dq = J^T (J J^T + lambda^2 I)^-1 e
    """
    scratch = mujoco.MjData(model)
    scratch.qpos[:] = data.qpos[:]
    for jid, val in initial_targets.items():
        ji = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, jid)
        if ji >= 0:
            scratch.qpos[int(model.jnt_qposadr[ji])] = val
    mujoco.mj_forward(model, scratch)

    q_idxs = [int(model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, j)]) for j in arm_joints]
    dofs = [int(model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, j)]) for j in arm_joints]
    jacp = np.zeros((3, model.nv), dtype=np.float64)

    err_norm = float(np.linalg.norm(target_mj - scratch.site_xpos[ee_site_id]))
    for _ in range(max_iters):
        err = target_mj - scratch.site_xpos[ee_site_id]
        err_norm = float(np.linalg.norm(err))
        if err_norm <= tol_m:
            break
        mujoco.mj_jacSite(model, scratch, jacp, None, ee_site_id)
        j_sub = jacp[:, dofs]
        jjt = j_sub @ j_sub.T + (damping * damping) * np.eye(3, dtype=np.float64)
        dq = j_sub.T @ np.linalg.solve(jjt, err)
        max_step = 0.22
        dq_n = float(np.linalg.norm(dq))
        if dq_n > max_step:
            dq = dq * (max_step / dq_n)

        for idx, jid in enumerate(arm_joints):
            lo, hi = JOINT_LIMITS[jid]
            if jid == "j_waist_yaw":
                lo, hi = max(lo, -0.35), min(hi, 0.35)
            qadr = q_idxs[idx]
            scratch.qpos[qadr] = max(lo, min(hi, float(scratch.qpos[qadr]) + 0.75 * float(dq[idx])))
        mujoco.mj_forward(model, scratch)

    solved = dict(initial_targets)
    for idx, jid in enumerate(arm_joints):
        solved[jid] = float(scratch.qpos[q_idxs[idx]])
    # Gentle wrist-down alignment
    solved["j_r_wrist_pitch"] = max(
        JOINT_LIMITS["j_r_wrist_pitch"][0],
        min(JOINT_LIMITS["j_r_wrist_pitch"][1], -0.15),
    )
    return solved, err_norm


def evaluate_precision_ik_100(
    n_trials: int = 100,
    unsupported_standing: bool = True,
) -> Dict[str, Any]:
    """
    Evaluates DLS Jacobian IK across `n_trials` randomized reachable targets.
    Reports stable-base vs unsupported-standing results separately.
    """
    runner = AuraSimulationRunner()
    assert runner.model is not None and runner.data is not None
    rng = np.random.default_rng(2026 if unsupported_standing else 1026)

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
                float(rng.uniform(-0.40, -0.08)),
                float(rng.uniform(-0.42, -0.20)),
                float(rng.uniform(0.92, 1.24)),
            ],
            dtype=np.float64,
        )

        # Solve DLS IK with closed-loop outer-loop gravity-sag integral compensation
        sag_offset = np.zeros(3, dtype=np.float64)
        q_goal, _ = solve_mujoco_dls_ik(runner.model, runner.data, ee_site, target_mj, NEUTRAL_POSE)
        for step in range(125):
            if not unsupported_standing and pelvis_jnt >= 0:
                qadr = int(runner.model.jnt_qposadr[pelvis_jnt])
                dadr = int(runner.model.jnt_dofadr[pelvis_jnt])
                runner.data.qpos[qadr : qadr + 7] = [0.0, 0.0, 0.910, 1.0, 0.0, 0.0, 0.0]
                runner.data.qvel[dadr : dadr + 6] = 0.0
            if step in (25, 40, 55, 70, 85, 100):
                ee_now = runner.data.site_xpos[ee_site]
                residual = target_mj - ee_now
                sag_offset = np.clip(sag_offset + 0.85 * residual, -0.22, 0.22)
                q_goal, _ = solve_mujoco_dls_ik(
                    runner.model, runner.data, ee_site, target_mj + sag_offset, q_goal, max_iters=25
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
