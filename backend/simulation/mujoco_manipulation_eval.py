"""
MK-06 Phase 6: MuJoCo Manipulation Evaluation across randomized object masses,
friction values, and target positions using actual MuJoCo physics & contact checks.
"""

from __future__ import annotations

import math
from typing import Any, Dict, List

import mujoco  # type: ignore
import numpy as np

from backend.simulation.mujoco_runner import AuraSimulationRunner, JOINT_IDS, JOINT_LIMITS, NEUTRAL_POSE


def evaluate_mujoco_arm_reaching_baseline(n_trials: int = 10) -> Dict[str, Any]:
    """
    Evaluates deterministic Jacobian-transpose reaching in MuJoCo physics across randomized
    object masses and surface friction values.
    """
    runner = AuraSimulationRunner()
    rng = np.random.default_rng(101)
    assert runner.model is not None and runner.data is not None

    ee_site = mujoco.mj_name2id(runner.model, mujoco.mjtObj.mjOBJ_SITE, "r_hand_ee")
    cube_id = mujoco.mj_name2id(runner.model, mujoco.mjtObj.mjOBJ_BODY, "obj_red_cube")
    arm_joints = [
        "j_waist_yaw",
        "j_waist_pitch",
        "j_r_shoulder_pitch",
        "j_r_shoulder_roll",
        "j_r_shoulder_yaw",
        "j_r_elbow_pitch",
    ]
    arm_q_idx = [mujoco.mj_name2id(runner.model, mujoco.mjtObj.mjOBJ_JOINT, j) for j in arm_joints]
    arm_dof = [int(runner.model.jnt_dofadr[ji]) for ji in arm_q_idx]

    errors_m: List[float] = []
    successes = 0
    falls = 0

    for trial in range(n_trials):
        runner.reset()
        # Randomize cube mass [0.3, 1.2] kg and friction [0.4, 1.1]
        if cube_id >= 0:
            runner.model.body_mass[cube_id] = float(rng.uniform(0.3, 1.2))
        runner.model.geom_friction[:, 0] = float(rng.uniform(0.45, 1.1))

        # Randomized reachable target near workbench
        target_mj = np.array(
            [
                float(rng.uniform(-0.28, -0.10)),
                float(rng.uniform(-0.48, -0.34)),
                float(rng.uniform(0.84, 1.02)),
            ],
            dtype=np.float64,
        )

        targets = dict(NEUTRAL_POSE)
        jacp = np.zeros((3, runner.model.nv), dtype=np.float64)
        for _ in range(90):
            ee_pos = runner.data.site_xpos[ee_site].copy()
            err_vec = target_mj - ee_pos
            if np.linalg.norm(err_vec) < 0.03:
                break
            mujoco.mj_jacSite(runner.model, runner.data, jacp, None, ee_site)
            j_sub = jacp[:, arm_dof]
            dq = 0.25 * (j_sub.T @ err_vec)
            for idx, jid in enumerate(arm_joints):
                lo, hi = JOINT_LIMITS[jid]
                targets[jid] = max(lo, min(hi, targets[jid] + float(dq[idx])))
            runner.set_targets(targets)
            runner.step(1.0 / 60.0)

        final_ee = runner.data.site_xpos[ee_site].copy()
        err_m = float(np.linalg.norm(target_mj - final_ee))
        st = runner.get_state_payload(60)
        if st["fallDetected"]:
            falls += 1
        elif err_m <= 0.08:
            successes += 1
        errors_m.append(err_m)

    return {
        "trials": n_trials,
        "successes": successes,
        "falls": falls,
        "success_rate": round(successes / max(1, n_trials), 3),
        "mean_ee_error_m": round(float(np.mean(errors_m)), 4),
        "max_ee_error_m": round(float(np.max(errors_m)), 4),
    }
