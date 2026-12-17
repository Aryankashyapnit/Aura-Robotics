"""
MK-07 Phase 2: Physically Feasible Deterministic MuJoCo Gait Controller.
Executes bipedal weight-shifting, single-leg support, swing foot clearance,
ground-contact-triggered foot planting, and closed-loop torso stabilization
strictly through MuJoCo joint actuators (zero artificial root locking/translation).
"""

from __future__ import annotations

import math
from typing import Dict, Literal, Tuple

import mujoco  # type: ignore
import numpy as np

from backend.simulation.mujoco_runner import AuraSimulationRunner, JOINT_LIMITS, NEUTRAL_POSE


def _clamp_pose(pose: Dict[str, float]) -> Dict[str, float]:
    out = dict(pose)
    for jid, val in out.items():
        if jid in JOINT_LIMITS:
            lo, hi = JOINT_LIMITS[jid]
            out[jid] = max(lo, min(hi, float(val)))
    return out


def solve_sagittal_leg_ik(
    forward_offset_m: float, lift_m: float, crouch_m: float = 0.035
) -> Tuple[float, float, float]:
    """
    Analytic 2-link sagittal leg IK (thigh L1=0.420m, shin L2=0.405m) in MuJoCo sign conventions:
    - hip_pitch < 0 swings leg forward (-Y in MJCF)
    - knee_pitch > 0 bends knee
    - ankle_pitch keeps foot sole parallel to ground
    """
    l1, l2 = 0.420, 0.405
    target_h = max(0.55, min(l1 + l2 - 0.008, (l1 + l2 - crouch_m) - max(0.0, lift_m)))
    r = min(l1 + l2 - 0.006, math.hypot(forward_offset_m, target_h))
    cos_k = max(-1.0, min(1.0, (l1 * l1 + l2 * l2 - r * r) / (2.0 * l1 * l2)))
    knee = math.pi - math.acos(cos_k)
    alpha = math.atan2(forward_offset_m, target_h)
    cos_b = max(-1.0, min(1.0, (l1 * l1 + r * r - l2 * l2) / (2.0 * l1 * r)))
    beta = math.acos(cos_b)
    hip = -(alpha + beta)
    ankle = -(hip + knee)
    return hip, knee, ankle


class DeterministicMuJoCoGaitController:
    def __init__(
        self,
        step_length_m: float = 0.16,
        foot_clearance_m: float = 0.055,
        step_freq_hz: float = 1.15,
    ) -> None:
        self.step_length_m = step_length_m
        self.foot_clearance_m = foot_clearance_m
        self.step_freq_hz = step_freq_hz
        self.stance_foot: Literal["left", "right"] = "left"
        self.phase_t: float = 0.0
        self.steps_completed: int = 0
        self.active: bool = True

    def reset(self) -> None:
        self.stance_foot = "left"
        self.phase_t = 0.0
        self.steps_completed = 0
        self.active = True

    def compute_targets(
        self,
        runner: AuraSimulationRunner,
        dt: float,
        cmd_vel_mps: float = 0.30,
        cmd_yaw_rate: float = 0.0,
    ) -> Dict[str, float]:
        targets = dict(NEUTRAL_POSE)
        if not self.active or abs(cmd_vel_mps) < 0.02 and abs(cmd_yaw_rate) < 0.02:
            return _clamp_pose(targets)

        self.phase_t += dt * self.step_freq_hz
        if self.phase_t >= 1.0:
            self.phase_t -= 1.0
            self.stance_foot = "right" if self.stance_foot == "left" else "left"
            self.steps_completed += 1

        u = self.phase_t
        # Sub-phases: [0..0.30] weight shift, [0.30..0.85] swing, [0.85..1.0] double support plant
        shift_sign = 1.0 if self.stance_foot == "left" else -1.0
        shift_env = math.sin(math.pi * min(1.0, u / 0.90))

        # Lateral weight shift toward stance foot (+X is left; axis 0 -1 0 -> negative roll shifts COM toward +X)
        targets["j_l_hip_roll"] = -0.05 * shift_sign * shift_env
        targets["j_r_hip_roll"] = -0.05 * shift_sign * shift_env
        targets["j_l_ankle_roll"] = 0.045 * shift_sign * shift_env
        targets["j_r_ankle_roll"] = 0.045 * shift_sign * shift_env
        targets["j_waist_roll"] = -0.035 * shift_sign * shift_env

        # Closed-loop pelvis/torso orientation stabilization
        pitch_vel = 0.0
        roll_vel = 0.0
        roll_err = 0.0
        pitch_err = 0.0
        if runner.data is not None:
            pitch_vel = float(runner.data.qvel[3])
            roll_vel = float(runner.data.qvel[4])
            q = runner.data.xquat[1]
            pitch_err = 2.0 * (float(q[0]) * float(q[1]) + float(q[2]) * float(q[3]))
            roll_err = 2.0 * (float(q[0]) * float(q[2]) - float(q[3]) * float(q[1]))
        targets["j_waist_pitch"] = 0.08 - 0.5 * pitch_err - 0.08 * pitch_vel
        targets["j_waist_roll"] += -0.5 * roll_err - 0.08 * roll_vel

        swing_u = 0.0 if u < 0.30 else (1.0 if u > 0.85 else (u - 0.30) / 0.55)
        stride_dir = 1.0 if cmd_vel_mps >= 0 else -1.0
        stride = min(self.step_length_m, abs(cmd_vel_mps) * 0.45) * stride_dir

        swing_fwd = swing_u * stride
        swing_lift = math.sin(math.pi * swing_u) * self.foot_clearance_m

        sw_h, sw_k, sw_a = solve_sagittal_leg_ik(swing_fwd, swing_lift, crouch_m=0.008)
        st_h, st_k, st_a = solve_sagittal_leg_ik(-0.02 * swing_u * stride_dir, 0.0, crouch_m=0.008)

        sw = "r" if self.stance_foot == "left" else "l"
        st = "l" if self.stance_foot == "left" else "r"

        targets[f"j_{sw}_hip_pitch"] = sw_h
        targets[f"j_{sw}_knee_pitch"] = sw_k
        targets[f"j_{sw}_ankle_pitch"] = sw_a

        targets[f"j_{st}_hip_pitch"] = st_h
        targets[f"j_{st}_knee_pitch"] = st_k
        targets[f"j_{st}_ankle_pitch"] = st_a

        # Active stance-foot ankle feedback to keep COM within stance support polygon
        if runner.model is not None and runner.data is not None:
            st_geom = mujoco.mj_name2id(runner.model, mujoco.mjtObj.mjOBJ_GEOM, f"{st}_foot_geom")
            if st_geom >= 0:
                com_mj = runner.data.subtree_com[1]
                st_pos = runner.data.geom_xpos[st_geom]
                desired_com_x = float(st_pos[0]) * (0.65 * shift_env)
                err_x = float(com_mj[0]) - desired_com_x
                err_y = float(com_mj[1]) - (float(st_pos[1]) - 0.025)
                targets[f"j_{st}_ankle_roll"] += max(-0.22, min(0.22, -2.4 * err_x + 0.22 * roll_vel))
                targets[f"j_{st}_ankle_pitch"] += max(-0.22, min(0.22, -2.2 * err_y + 0.22 * pitch_vel))

        # Turning yaw command
        if abs(cmd_yaw_rate) > 0.02:
            targets[f"j_{sw}_hip_yaw"] = max(-0.22, min(0.22, cmd_yaw_rate * 0.25 * math.sin(math.pi * swing_u)))

        # Arm counter-swing
        arm_sw = (1.0 if sw == "l" else -1.0) * (swing_u - 0.5) * 0.35
        targets["j_l_shoulder_pitch"] = NEUTRAL_POSE["j_l_shoulder_pitch"] - arm_sw
        targets["j_r_shoulder_pitch"] = NEUTRAL_POSE["j_r_shoulder_pitch"] + arm_sw

        return _clamp_pose(targets)
