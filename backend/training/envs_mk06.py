"""
MK-06 Physics-Driven Gymnasium Environments:
1. AuraRobustStandingEnv: 30s domain-randomized standing balance with external pushes,
   friction/mass randomization, sensor noise, and residual lower-body PPO control.
2. AuraCurriculumLocomotionEnv: 8-stage curriculum walking environment (standing -> weight shift
   -> single support -> stepping -> forward walk -> velocity tracking -> turning -> stopping)
   with zero artificial root translation or locking.
"""

from __future__ import annotations

import math
from typing import Any, Dict, List, Optional, Tuple

import gymnasium as gym
from gymnasium import spaces
import mujoco  # type: ignore
import numpy as np

from backend.simulation.mujoco_runner import AuraSimulationRunner, JOINT_IDS, JOINT_LIMITS, NEUTRAL_POSE

LOWER_BODY_ACTION_JOINTS: List[str] = [
    "j_waist_pitch",
    "j_waist_roll",
    "j_l_hip_yaw",
    "j_l_hip_roll",
    "j_l_hip_pitch",
    "j_l_knee_pitch",
    "j_l_ankle_pitch",
    "j_l_ankle_roll",
    "j_r_hip_yaw",
    "j_r_hip_roll",
    "j_r_hip_pitch",
    "j_r_knee_pitch",
    "j_r_ankle_pitch",
    "j_r_ankle_roll",
]


def _quat_to_tilt_rad(wxyz: np.ndarray) -> float:
    w, x, y, z = float(wxyz[0]), float(wxyz[1]), float(wxyz[2]), float(wxyz[3])
    # Local +Z axis in world frame: [2(xz+wy), 2(yz-wx), 1 - 2(x^2+y^2)]
    zz = max(-1.0, min(1.0, 1.0 - 2.0 * (x * x + y * y)))
    return math.acos(zz)


class AuraRobustStandingEnv(gym.Env):
    """Domain-randomized 30s standing balance environment (50 Hz control, residual lower-body RL)."""

    metadata = {"render_modes": []}

    def __init__(self, max_steps: int = 1500, enable_disturbance: bool = True) -> None:
        super().__init__()
        self.runner = AuraSimulationRunner()
        self.max_steps = max_steps
        self.enable_disturbance = enable_disturbance
        self.step_count = 0
        self.prev_action = np.zeros(len(LOWER_BODY_ACTION_JOINTS), dtype=np.float32)

        self._base_masses = (
            self.runner.model.body_mass.copy() if self.runner.model is not None else np.ones(1)
        )
        self._floor_id = (
            mujoco.mj_name2id(self.runner.model, mujoco.mjtObj.mjOBJ_GEOM, "floor")
            if self.runner.model is not None
            else -1
        )
        self._pelvis_id = (
            mujoco.mj_name2id(self.runner.model, mujoco.mjtObj.mjOBJ_BODY, "link_pelvis")
            if self.runner.model is not None
            else -1
        )
        self._torso_id = (
            mujoco.mj_name2id(self.runner.model, mujoco.mjtObj.mjOBJ_BODY, "link_torso")
            if self.runner.model is not None
            else -1
        )

        self.action_space = spaces.Box(
            low=-1.0, high=1.0, shape=(len(LOWER_BODY_ACTION_JOINTS),), dtype=np.float32
        )
        # Obs: q(14) + qd(14) + com(3) + torso_tilt(1) + foot_contacts(2) + prev_action(14) = 48
        self.observation_space = spaces.Box(low=-np.inf, high=np.inf, shape=(48,), dtype=np.float32)

    def _get_obs(self, noisy: bool = True) -> np.ndarray:
        q = [self.runner.angles[j] for j in LOWER_BODY_ACTION_JOINTS]
        qd = [self.runner.velocities[j] for j in LOWER_BODY_ACTION_JOINTS]
        st = self.runner.get_state_payload(physics_hz=50)
        com = st["comWorld"]
        tilt = 0.0
        if self.runner.data is not None and self._torso_id >= 0:
            tilt = _quat_to_tilt_rad(self.runner.data.xquat[self._torso_id])
        fc = st["footContacts"]
        contacts = [1.0 if fc["left"] else 0.0, 1.0 if fc["right"] else 0.0]
        obs = np.array(q + qd + list(com) + [tilt] + contacts + list(self.prev_action), dtype=np.float32)
        if noisy:
            obs[:28] += self.np_random.normal(0.0, 0.006, size=28).astype(np.float32)
        return obs

    def reset(
        self, *, seed: Optional[int] = None, options: Optional[Dict[str, Any]] = None
    ) -> Tuple[np.ndarray, Dict[str, Any]]:
        super().reset(seed=seed)
        self.step_count = 0
        self.prev_action = np.zeros(len(LOWER_BODY_ACTION_JOINTS), dtype=np.float32)
        self.runner.balance_enabled = True
        self.runner.reset()

        if self.runner.model is not None and self.runner.data is not None:
            # Randomize floor friction [0.55, 1.15] and link masses [0.90, 1.10]
            if self._floor_id >= 0:
                self.runner.model.geom_friction[self._floor_id, 0] = float(
                    self.np_random.uniform(0.55, 1.15)
                )
            mass_scale = self.np_random.uniform(0.90, 1.10, size=self._base_masses.shape)
            self.runner.model.body_mass[:] = self._base_masses * mass_scale

            # Small randomized initial joint & orientation perturbations
            for jid in LOWER_BODY_ACTION_JOINTS:
                jidx = mujoco.mj_name2id(self.runner.model, mujoco.mjtObj.mjOBJ_JOINT, jid)
                if jidx >= 0:
                    qadr = self.runner.model.jnt_qposadr[jidx]
                    lo, hi = JOINT_LIMITS[jid]
                    pert = float(self.np_random.uniform(-0.04, 0.04))
                    self.runner.data.qpos[qadr] = max(lo, min(hi, NEUTRAL_POSE[jid] + pert))
            # Perturb initial pelvis pitch/roll slightly (~1.5 deg)
            self.runner.data.qpos[4] += float(self.np_random.uniform(-0.015, 0.015))
            self.runner.data.qpos[5] += float(self.np_random.uniform(-0.015, 0.015))
            mujoco.mj_forward(self.runner.model, self.runner.data)

        return self._get_obs(noisy=True), {"simTime": 0.0}

    def step(self, action: np.ndarray) -> Tuple[np.ndarray, float, bool, bool, Dict[str, Any]]:
        self.step_count += 1
        act = np.clip(np.asarray(action, dtype=np.float32), -1.0, 1.0)
        targets = dict(NEUTRAL_POSE)
        for idx, jid in enumerate(LOWER_BODY_ACTION_JOINTS):
            lo, hi = JOINT_LIMITS[jid]
            targets[jid] = max(lo, min(hi, NEUTRAL_POSE[jid] + float(act[idx]) * 0.022))
        self.runner.set_targets(targets)

        # Apply small external push disturbances at t=2.0s and t=10.0s
        if (
            self.enable_disturbance
            and self.runner.data is not None
            and self._pelvis_id >= 0
            and self.step_count in (100, 500)
        ):
            self.runner.data.xfrc_applied[self._pelvis_id, 0] = float(self.np_random.uniform(-12.0, 12.0))
            self.runner.data.xfrc_applied[self._pelvis_id, 1] = float(self.np_random.uniform(-12.0, 12.0))
        elif self.runner.data is not None and self._pelvis_id >= 0:
            self.runner.data.xfrc_applied[self._pelvis_id, :] = 0.0

        self.runner.step(0.02)  # 50 Hz
        st = self.runner.get_state_payload(physics_hz=50)
        fall = bool(st["fallDetected"])
        tilt_rad = (
            _quat_to_tilt_rad(self.runner.data.xquat[self._torso_id])
            if (self.runner.data is not None and self._torso_id >= 0)
            else 0.0
        )

        # Measure foot sliding speed & actuator effort
        foot_slide_mps = 0.0
        if self.runner.data is not None:
            l_id = mujoco.mj_name2id(self.runner.model, mujoco.mjtObj.mjOBJ_BODY, "link_l_foot")
            r_id = mujoco.mj_name2id(self.runner.model, mujoco.mjtObj.mjOBJ_BODY, "link_r_foot")
            if l_id >= 0 and r_id >= 0:
                foot_slide_mps = 0.5 * (
                    float(np.linalg.norm(self.runner.data.cvel[l_id, 3:5]))
                    + float(np.linalg.norm(self.runner.data.cvel[r_id, 3:5]))
                )

        mean_torque = float(np.mean([abs(self.runner.torques[j]) for j in LOWER_BODY_ACTION_JOINTS]))
        action_delta = float(np.mean(np.abs(act - self.prev_action)))
        self.prev_action = act

        fc = st["footContacts"]
        both_feet = 1.0 if (fc["left"] and fc["right"]) else -0.5
        reward = (
            (1.5 if not fall else -15.0)
            + 0.4 * both_feet
            - 1.8 * tilt_rad
            - 0.3 * foot_slide_mps
            - 0.004 * mean_torque
            - 0.15 * action_delta
        )

        terminated = fall
        truncated = self.step_count >= self.max_steps
        return (
            self._get_obs(noisy=True),
            float(reward),
            terminated,
            truncated,
            {
                "fall": fall,
                "simTime": st["simTime"],
                "torso_tilt_deg": round(math.degrees(tilt_rad), 3),
                "foot_slide_mps": round(foot_slide_mps, 4),
                "mean_torque_nm": round(mean_torque, 2),
                "is_success": (not fall) and truncated,
            },
        )


class AuraCurriculumLocomotionEnv(gym.Env):
    """
    8-stage curriculum bipedal locomotion environment in MuJoCo:
    1: standing, 2: weight shift, 3: single-leg support, 4: stepping,
    5: forward walk, 6: velocity tracking, 7: turning, 8: stopping.
    Never translates or locks the robot root artificially.
    """

    metadata = {"render_modes": []}

    def __init__(
        self,
        stage: int = 5,
        target_vel_mps: float = 0.35,
        target_yaw_rate: float = 0.0,
        max_steps: int = 400,
    ) -> None:
        super().__init__()
        self.runner = AuraSimulationRunner()
        self.stage = max(1, min(8, stage))
        self.target_vel_mps = target_vel_mps
        self.target_yaw_rate = target_yaw_rate
        self.max_steps = max_steps
        self.step_count = 0
        self.prev_action = np.zeros(len(LOWER_BODY_ACTION_JOINTS), dtype=np.float32)

        self._torso_id = (
            mujoco.mj_name2id(self.runner.model, mujoco.mjtObj.mjOBJ_BODY, "link_torso")
            if self.runner.model is not None
            else -1
        )
        self.action_space = spaces.Box(
            low=-1.0, high=1.0, shape=(len(LOWER_BODY_ACTION_JOINTS),), dtype=np.float32
        )
        # Obs: q(14) + qd(14) + com(3) + pelvis_vel(3) + tilt(1) + contacts(2) + cmd(2) + prev_act(14) = 53
        self.observation_space = spaces.Box(low=-np.inf, high=np.inf, shape=(53,), dtype=np.float32)

    def _gait_reference(self, t: float) -> Dict[str, float]:
        """Physically meaningful CPG-inspired joint reference scaled by curriculum stage."""
        ref = dict(NEUTRAL_POSE)
        if self.stage == 1:
            return ref
        freq = 1.6  # Hz step cycle
        phase = 2.0 * math.pi * freq * t
        amp = 0.0 if self.stage == 2 else (0.14 if self.stage <= 4 else 0.24)
        if self.stage == 8:
            amp = 0.0

        # Lateral weight shift & forward gait reference
        ref["j_waist_pitch"] = 0.03 if self.stage >= 4 else 0.0
        ref["j_waist_roll"] = 0.05 * math.sin(phase)
        ref["j_l_hip_roll"] = 0.04 * math.sin(phase)
        ref["j_r_hip_roll"] = 0.04 * math.sin(phase)

        if amp > 0:
            l_swing = max(0.0, math.sin(phase))
            r_swing = max(0.0, -math.sin(phase))
            ref["j_l_hip_pitch"] = -0.18 * math.sin(phase)
            ref["j_r_hip_pitch"] = 0.18 * math.sin(phase)
            ref["j_l_knee_pitch"] = 0.28 * l_swing
            ref["j_r_knee_pitch"] = 0.28 * r_swing
            ref["j_l_ankle_pitch"] = -0.12 * l_swing
            ref["j_r_ankle_pitch"] = -0.12 * r_swing
        if self.stage == 7:
            ref["j_l_hip_yaw"] = 0.12 * math.sin(phase)
            ref["j_r_hip_yaw"] = -0.12 * math.sin(phase)
        return ref

    def _get_obs(self) -> np.ndarray:
        q = [self.runner.angles[j] for j in LOWER_BODY_ACTION_JOINTS]
        qd = [self.runner.velocities[j] for j in LOWER_BODY_ACTION_JOINTS]
        st = self.runner.get_state_payload(physics_hz=50)
        com = st["comWorld"]
        p_vel = [0.0, 0.0, 0.0]
        if self.runner.data is not None:
            p_vel = [float(self.runner.data.qvel[0]), float(-self.runner.data.qvel[1]), float(self.runner.data.qvel[2])]
        tilt = (
            _quat_to_tilt_rad(self.runner.data.xquat[self._torso_id])
            if (self.runner.data is not None and self._torso_id >= 0)
            else 0.0
        )
        fc = st["footContacts"]
        contacts = [1.0 if fc["left"] else 0.0, 1.0 if fc["right"] else 0.0]
        cmd = [self.target_vel_mps, self.target_yaw_rate]
        return np.array(
            q + qd + list(com) + p_vel + [tilt] + contacts + cmd + list(self.prev_action), dtype=np.float32
        )

    def reset(
        self, *, seed: Optional[int] = None, options: Optional[Dict[str, Any]] = None
    ) -> Tuple[np.ndarray, Dict[str, Any]]:
        super().reset(seed=seed)
        self.step_count = 0
        self.prev_action = np.zeros(len(LOWER_BODY_ACTION_JOINTS), dtype=np.float32)
        self.runner.balance_enabled = True
        self.runner.reset()
        # Clear tabletop fixtures out of the 2m+ flat walking lane when testing open-floor locomotion
        if self.runner.model is not None and self.runner.data is not None:
            for bname in ("workbench_table", "obj_red_cube", "obj_target_bin"):
                bid = mujoco.mj_name2id(self.runner.model, mujoco.mjtObj.mjOBJ_BODY, bname)
                if bid >= 0:
                    self.runner.model.body_pos[bid][1] = -6.0
            mujoco.mj_forward(self.runner.model, self.runner.data)
        return self._get_obs(), {"stage": self.stage}

    def step(self, action: np.ndarray) -> Tuple[np.ndarray, float, bool, bool, Dict[str, Any]]:
        self.step_count += 1
        t = self.step_count * 0.02
        act = np.clip(np.asarray(action, dtype=np.float32), -1.0, 1.0)
        ref = self._gait_reference(t)

        targets = dict(NEUTRAL_POSE)
        for idx, jid in enumerate(LOWER_BODY_ACTION_JOINTS):
            lo, hi = JOINT_LIMITS[jid]
            targets[jid] = max(lo, min(hi, ref.get(jid, 0.0) + float(act[idx]) * 0.28))
        self.runner.set_targets(targets)
        self.runner.step(0.02)

        st = self.runner.get_state_payload(physics_hz=50)
        fall = bool(st["fallDetected"])
        fwd_dist_m = float(st["rootPosition"][2])
        fwd_vel_mps = float(-self.runner.data.qvel[1]) if self.runner.data is not None else 0.0
        tilt_rad = (
            _quat_to_tilt_rad(self.runner.data.xquat[self._torso_id])
            if (self.runner.data is not None and self._torso_id >= 0)
            else 0.0
        )
        mean_torque = float(np.mean([abs(self.runner.torques[j]) for j in LOWER_BODY_ACTION_JOINTS]))
        self.prev_action = act

        vel_err = abs(fwd_vel_mps - self.target_vel_mps)
        vel_reward = math.exp(-4.0 * vel_err * vel_err) if self.stage >= 4 else 0.0
        fc = st["footContacts"]
        support_bonus = 0.5 if (fc["left"] or fc["right"]) else -0.8

        reward = (
            (1.0 if not fall else -15.0)
            + 2.2 * vel_reward
            + support_bonus
            - 1.4 * tilt_rad
            - 0.003 * mean_torque
        )
        terminated = fall
        truncated = self.step_count >= self.max_steps
        return (
            self._get_obs(),
            float(reward),
            terminated,
            truncated,
            {
                "fall": fall,
                "walk_distance_m": round(fwd_dist_m, 4),
                "fwd_vel_mps": round(fwd_vel_mps, 4),
                "vel_err_mps": round(vel_err, 4),
                "torso_tilt_deg": round(math.degrees(tilt_rad), 3),
                "is_success": (not fall) and (fwd_dist_m >= 2.0 if self.stage >= 5 else truncated),
            },
        )
