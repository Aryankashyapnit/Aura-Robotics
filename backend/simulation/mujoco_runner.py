"""
Optional MuJoCo 35-DOF simulation runner for AURA MK-02.
Uses native `mujoco` with calibrated RK4 substeps when installed; falls back cleanly
to a clamped deterministic Python kinematic integrator (`python_kinematic`) otherwise.
"""

import math
import os
from typing import Any, Dict, Tuple
from backend.controllers.pd_controller import JointPDController

try:
    import mujoco  # type: ignore

    HAS_MUJOCO = True
except ImportError:
    mujoco = None
    HAS_MUJOCO = False

DEG = math.pi / 180.0

JOINT_LIMITS: Dict[str, Tuple[float, float]] = {
    "j_neck_yaw": (-70 * DEG, 70 * DEG),
    "j_neck_pitch": (-32 * DEG, 38 * DEG),
    "j_waist_yaw": (-45 * DEG, 45 * DEG),
    "j_waist_pitch": (-25 * DEG, 45 * DEG),
    "j_waist_roll": (-22 * DEG, 22 * DEG),
    "j_l_shoulder_pitch": (-165 * DEG, 65 * DEG),
    "j_l_shoulder_roll": (-15 * DEG, 120 * DEG),
    "j_l_shoulder_yaw": (-90 * DEG, 90 * DEG),
    "j_l_elbow_pitch": (-135 * DEG, 0.0),
    "j_l_forearm_roll": (-110 * DEG, 110 * DEG),
    "j_l_wrist_pitch": (-65 * DEG, 65 * DEG),
    "j_l_wrist_roll": (-45 * DEG, 45 * DEG),
    "j_l_fingers_curl": (-85 * DEG, 10 * DEG),
    "j_l_thumb_curl": (-65 * DEG, 15 * DEG),
    "j_r_shoulder_pitch": (-165 * DEG, 65 * DEG),
    "j_r_shoulder_roll": (-120 * DEG, 15 * DEG),
    "j_r_shoulder_yaw": (-90 * DEG, 90 * DEG),
    "j_r_elbow_pitch": (-135 * DEG, 0.0),
    "j_r_forearm_roll": (-110 * DEG, 110 * DEG),
    "j_r_wrist_pitch": (-65 * DEG, 65 * DEG),
    "j_r_wrist_roll": (-45 * DEG, 45 * DEG),
    "j_r_fingers_curl": (-10 * DEG, 85 * DEG),
    "j_r_thumb_curl": (-15 * DEG, 65 * DEG),
    "j_l_hip_yaw": (-45 * DEG, 45 * DEG),
    "j_l_hip_roll": (-25 * DEG, 45 * DEG),
    "j_l_hip_pitch": (-115 * DEG, 35 * DEG),
    "j_l_knee_pitch": (0.0, 135 * DEG),
    "j_l_ankle_pitch": (-56 * DEG, 45 * DEG),
    "j_l_ankle_roll": (-25 * DEG, 25 * DEG),
    "j_r_hip_yaw": (-45 * DEG, 45 * DEG),
    "j_r_hip_roll": (-45 * DEG, 25 * DEG),
    "j_r_hip_pitch": (-115 * DEG, 35 * DEG),
    "j_r_knee_pitch": (0.0, 135 * DEG),
    "j_r_ankle_pitch": (-56 * DEG, 45 * DEG),
    "j_r_ankle_roll": (-25 * DEG, 25 * DEG),
}

JOINT_IDS = list(JOINT_LIMITS.keys())


class AuraSimulationRunner:
    def __init__(self) -> None:
        self.sim_time: float = 0.0
        self.targets: Dict[str, float] = {jid: 0.0 for jid in JOINT_IDS}
        self.angles: Dict[str, float] = {jid: 0.0 for jid in JOINT_IDS}
        self.velocities: Dict[str, float] = {jid: 0.0 for jid in JOINT_IDS}
        self.torques: Dict[str, float] = {jid: 0.0 for jid in JOINT_IDS}
        self.pd = JointPDController()
        self.engine = "mujoco" if HAS_MUJOCO else "python_kinematic"

        self.model = None
        self.data = None
        sim_dir = os.path.dirname(__file__)
        mjcf_path = os.path.join(sim_dir, "aura_mk02.xml")
        if not os.path.exists(mjcf_path):
            mjcf_path = os.path.join(sim_dir, "aura_mk01.xml")
        if HAS_MUJOCO and os.path.exists(mjcf_path):
            self.model = mujoco.MjModel.from_xml_path(mjcf_path)
            self.data = mujoco.MjData(self.model)

    def _clamp(self, jid: str, val: float) -> float:
        lo, hi = JOINT_LIMITS[jid]
        return max(lo, min(hi, float(val)))

    def reset(self) -> Dict[str, Any]:
        self.sim_time = 0.0
        self.targets = {jid: 0.0 for jid in JOINT_IDS}
        self.angles = {jid: 0.0 for jid in JOINT_IDS}
        self.velocities = {jid: 0.0 for jid in JOINT_IDS}
        self.torques = {jid: 0.0 for jid in JOINT_IDS}
        if self.model is not None and self.data is not None:
            mujoco.mj_resetData(self.model, self.data)
            mujoco.mj_forward(self.model, self.data)
        return self.get_state_payload(physics_hz=60)

    def set_targets(self, new_targets: Dict[str, float]) -> None:
        for jid, val in new_targets.items():
            if jid in self.targets and isinstance(val, (int, float)) and math.isfinite(val):
                self.targets[jid] = self._clamp(jid, val)

    def step(self, dt: float = 1.0 / 60.0) -> Dict[str, float]:
        safe_dt = max(1e-4, min(0.05, dt))
        self.sim_time += safe_dt
        if self.model is not None and self.data is not None:
            for jid in JOINT_IDS:
                act_name = f"act_{jid[2:]}" if jid.startswith("j_") else jid
                act_idx = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, act_name)
                if act_idx >= 0:
                    self.data.ctrl[act_idx] = self.targets.get(jid, 0.0)
            model_dt = max(1e-4, float(self.model.opt.timestep))
            n_substeps = max(1, round(safe_dt / model_dt))
            for _ in range(n_substeps):
                mujoco.mj_step(self.model, self.data)
            for jid in JOINT_IDS:
                jid_idx = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, jid)
                if jid_idx >= 0:
                    qpos_adr = self.model.jnt_qposadr[jid_idx]
                    dof_adr = self.model.jnt_dofadr[jid_idx]
                    self.angles[jid] = float(self.data.qpos[qpos_adr])
                    self.velocities[jid] = float(self.data.qvel[dof_adr])
                act_name = f"act_{jid[2:]}" if jid.startswith("j_") else jid
                act_idx = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, act_name)
                if act_idx >= 0:
                    self.torques[jid] = float(self.data.actuator_force[act_idx])
        else:
            prev = dict(self.angles)
            self.angles = self.pd.step_kinematic(self.targets, self.angles, safe_dt, JOINT_LIMITS)
            for jid in JOINT_IDS:
                vel = (self.angles[jid] - prev[jid]) / safe_dt
                self.velocities[jid] = vel
                self.torques[jid] = self.pd.compute_torque(self.targets[jid], self.angles[jid], vel)
        return self.angles

    def get_state_payload(self, physics_hz: int = 60) -> Dict[str, Any]:
        foot_contacts = {"left": True, "right": True}
        com_three = [0.0, 0.94, 0.01]
        if self.model is not None and self.data is not None:
            l_sid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SENSOR, "l_foot_touch")
            r_sid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SENSOR, "r_foot_touch")
            if l_sid >= 0:
                foot_contacts["left"] = float(self.data.sensordata[self.model.sensor_adr[l_sid]]) > 0.5
            if r_sid >= 0:
                foot_contacts["right"] = float(self.data.sensordata[self.model.sensor_adr[r_sid]]) > 0.5
            # Map MJCF (X left, -Y forward, Z up) -> Three.js (X left, Y up, Z forward)
            c = self.data.subtree_com[1] if self.model.nbody > 1 else [0.0, 0.0, 0.94]
            com_three = [float(c[0]), float(c[2]), float(-c[1])]

        return {
            "type": "joint_state",
            "simTime": round(self.sim_time, 4),
            "physicsHz": physics_hz,
            "engine": self.engine,
            "jointCount": len(JOINT_IDS),
            "angles": dict(self.angles),
            "velocities": dict(self.velocities),
            "torques": dict(self.torques),
            "footContacts": foot_contacts,
            "comWorld": com_three,
        }
