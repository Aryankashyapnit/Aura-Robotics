"""
Optional MuJoCo simulation runner for AURA MK-01.
Uses `mujoco` when installed; falls back cleanly to a deterministic Python kinematic
integrator (`python_kinematic`) if MuJoCo native libraries are unavailable.
"""

import os
from typing import Dict
from backend.controllers.pd_controller import JointPDController

try:
    import mujoco  # type: ignore

    HAS_MUJOCO = True
except ImportError:
    mujoco = None
    HAS_MUJOCO = False

JOINT_IDS = [
    "j_neck_yaw",
    "j_neck_pitch",
    "j_waist_yaw",
    "j_waist_pitch",
    "j_waist_roll",
    "j_l_shoulder_pitch",
    "j_l_shoulder_roll",
    "j_l_shoulder_yaw",
    "j_l_elbow_pitch",
    "j_l_forearm_roll",
    "j_l_wrist_pitch",
    "j_l_wrist_roll",
    "j_r_shoulder_pitch",
    "j_r_shoulder_roll",
    "j_r_shoulder_yaw",
    "j_r_elbow_pitch",
    "j_r_forearm_roll",
    "j_r_wrist_pitch",
    "j_r_wrist_roll",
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


class AuraSimulationRunner:
    def __init__(self) -> None:
        self.sim_time: float = 0.0
        self.targets: Dict[str, float] = {jid: 0.0 for jid in JOINT_IDS}
        self.angles: Dict[str, float] = {jid: 0.0 for jid in JOINT_IDS}
        self.pd = JointPDController()
        self.engine = "mujoco" if HAS_MUJOCO else "python_kinematic"

        self.model = None
        self.data = None
        mjcf_path = os.path.join(os.path.dirname(__file__), "aura_mk01.xml")
        if HAS_MUJOCO and os.path.exists(mjcf_path):
            self.model = mujoco.MjModel.from_xml_path(mjcf_path)
            self.data = mujoco.MjData(self.model)

    def set_targets(self, new_targets: Dict[str, float]) -> None:
        for jid, val in new_targets.items():
            if jid in self.targets and isinstance(val, (int, float)):
                self.targets[jid] = float(val)

    def step(self, dt: float = 1.0 / 60.0) -> Dict[str, float]:
        self.sim_time += dt
        if self.model is not None and self.data is not None:
            for jid in JOINT_IDS:
                act_name = f"act_{jid[2:]}" if jid.startswith("j_") else jid
                act_idx = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, act_name)
                if act_idx >= 0:
                    self.data.ctrl[act_idx] = self.targets.get(jid, 0.0)
            mujoco.mj_step(self.model, self.data)
            for jid in JOINT_IDS:
                jid_idx = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, jid)
                if jid_idx >= 0:
                    qpos_adr = self.model.jnt_qposadr[jid_idx]
                    self.angles[jid] = float(self.data.qpos[qpos_adr])
        else:
            self.angles = self.pd.step_kinematic(self.targets, self.angles, dt)
        return self.angles
