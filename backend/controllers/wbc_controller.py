"""
MK-10 Section 6: Contact-Constrained Whole-Body Controller (WBC).
Note on Approximation: Uses a task-priority position-controlled Jacobian + sagittal leg IK
+ MPC ZMP/COM tracking formulation (documented position-control approximation rather than
full floating-base torque inverse dynamics). Prioritizes balance, contact constraints,
and joint limits over arm target tracking.
"""

from __future__ import annotations

from typing import Any, Dict, Optional, Tuple

import numpy as np

from backend.controllers.mujoco_gait_controller import solve_sagittal_leg_ik
from backend.controllers.whole_body_ik import solve_whole_body_ik
from backend.simulation.mujoco_runner import AuraSimulationRunner, JOINT_LIMITS, NEUTRAL_POSE


class ContactConstrainedWBC:
    def __init__(self, stance_hip_spacing_m: float = 0.105) -> None:
        self.stance_hip_spacing_m = stance_hip_spacing_m

    def compute_joint_targets(
        self,
        runner: AuraSimulationRunner,
        state_est: Dict[str, Any],
        com_ref_xy: Tuple[float, float],
        zmp_cmd_xy: Tuple[float, float],
        support_leg: Optional[str] = None,  # None='double', 'left', 'right'
        swing_fwd_m: float = 0.0,
        swing_lift_m: float = 0.0,
        crouch_m: float = 0.020,
        ee_site_id: int = -1,
        ee_target_mj: Optional[np.ndarray] = None,
        allow_crouch: bool = True,
    ) -> Dict[str, float]:
        targets = dict(NEUTRAL_POSE)

        # 1. Torso stabilization from state estimator (MJCF: X=pitch, Y=roll, Z=yaw)
        rx_pitch, ry_roll, _ = state_est["torsoRpyRad"]
        wx_pitch, wy_roll, _ = state_est["angularVelRadS"]

        # 2. Lateral COM tracking via hip_roll + waist_roll counter-lean + stance ankle_roll
        com_x = float(state_est["groundTruth"]["comPosMjcf"][0])
        target_com_x = float(com_ref_xy[0])
        # Negative j_hip_roll moves pelvis toward +X (left foot)
        hip_roll_ff = -1.05 * target_com_x - 0.35 * (target_com_x - com_x)
        hip_roll_ff = max(-0.18, min(0.18, hip_roll_ff))

        targets["j_l_hip_roll"] = hip_roll_ff
        targets["j_r_hip_roll"] = hip_roll_ff
        # Keep foot soles parallel to ground (+ankle_roll cancels -hip_roll)
        targets["j_l_ankle_roll"] = -0.92 * hip_roll_ff
        targets["j_r_ankle_roll"] = -0.92 * hip_roll_ff

        # Torso upright stabilization (axis 0 -1 0 for roll, axis 1 0 0 for pitch)
        targets["j_waist_roll"] = max(-0.22, min(0.22, 0.55 * hip_roll_ff - 0.45 * ry_roll - 0.06 * wy_roll))
        targets["j_waist_pitch"] = max(-0.18, min(0.22, -0.45 * rx_pitch - 0.06 * wx_pitch))

        # 3. Stance & Swing Leg Sagittal Tracking
        st_h, st_k, st_a = solve_sagittal_leg_ik(0.0, 0.0, crouch_m=crouch_m)
        if support_leg == "left":
            targets["j_l_hip_pitch"] = st_h
            targets["j_l_knee_pitch"] = st_k
            targets["j_l_ankle_pitch"] = st_a
            sw_h, sw_k, sw_a = solve_sagittal_leg_ik(swing_fwd_m, swing_lift_m, crouch_m=crouch_m)
            targets["j_r_hip_pitch"] = sw_h
            targets["j_r_knee_pitch"] = sw_k
            targets["j_r_ankle_pitch"] = sw_a
        elif support_leg == "right":
            targets["j_r_hip_pitch"] = st_h
            targets["j_r_knee_pitch"] = st_k
            targets["j_r_ankle_pitch"] = st_a
            sw_h, sw_k, sw_a = solve_sagittal_leg_ik(swing_fwd_m, swing_lift_m, crouch_m=crouch_m)
            targets["j_l_hip_pitch"] = sw_h
            targets["j_l_knee_pitch"] = sw_k
            targets["j_l_ankle_pitch"] = sw_a
        else:
            for s in ("l", "r"):
                targets[f"j_{s}_hip_pitch"] = st_h
                targets[f"j_{s}_knee_pitch"] = st_k
                targets[f"j_{s}_ankle_pitch"] = st_a

        # 4. Lower-priority End-Effector tracking (if requested)
        if ee_target_mj is not None and ee_site_id >= 0 and runner.model is not None and runner.data is not None:
            ik_pose, _ = solve_whole_body_ik(
                runner.model,
                runner.data,
                ee_site_id,
                ee_target_mj,
                targets,
                allow_crouch=allow_crouch,
            )
            # Preserve WBC balance lower-body if not crouching, or blend waist yaw/arm joints
            for jid, val in ik_pose.items():
                if "_shoulder_" in jid or "_elbow_" in jid or "_forearm_" in jid or "_wrist_" in jid or jid == "j_waist_yaw":
                    targets[jid] = val
                elif allow_crouch and ("_knee_" in jid or "_hip_pitch" in jid or "_ankle_pitch" in jid):
                    targets[jid] = val

        # 5. Coordinate low-level runner balance target with MPC ZMP command
        runner.balance_enabled = True
        runner.balance_target_xy = (float(zmp_cmd_xy[0]), float(zmp_cmd_xy[1]))

        # 6. Strict joint limit enforcement
        for jid, val in list(targets.items()):
            if jid in JOINT_LIMITS:
                lo, hi = JOINT_LIMITS[jid]
                targets[jid] = max(lo, min(hi, float(val)))
        return targets
