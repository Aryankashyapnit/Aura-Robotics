"""
Optional MuJoCo 35-DOF simulation runner for AURA MK-03.
Uses native `mujoco` with calibrated RK4 substeps, touch contact forces,
floating-base root synchronization, standing balance control, and fall detection;
falls back cleanly to a clamped deterministic Python kinematic integrator otherwise.
"""

import math
import os
from typing import Any, Dict, List, Optional, Tuple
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

NEUTRAL_POSE: Dict[str, float] = {
    **{jid: 0.0 for jid in JOINT_IDS},
    "j_l_shoulder_pitch": -6 * DEG,
    "j_l_shoulder_roll": 7 * DEG,
    "j_l_elbow_pitch": -14 * DEG,
    "j_r_shoulder_pitch": -6 * DEG,
    "j_r_shoulder_roll": -7 * DEG,
    "j_r_elbow_pitch": -14 * DEG,
}


def _mjcf_quat_to_threejs(wxyz: Tuple[float, float, float, float]) -> List[float]:
    """Converts MuJoCo Z-up (w, x, y, z) body quaternion into Three.js Y-up (x, y, z, w)."""
    w, x, y, z = wxyz
    # Rotation -90 deg around X maps MuJoCo (X, Y, Z) -> Three.js (X, Z, -Y):
    # q_three = q_rx(-90) * q_mjcf * q_rx(+90) == [x, z, -y, w]
    return [float(x), float(z), float(-y), float(w)]


class AuraSimulationRunner:
    def __init__(self) -> None:
        self.sim_time: float = 0.0
        self._step_remainder = 0.0
        self.targets: Dict[str, float] = dict(NEUTRAL_POSE)
        self.angles: Dict[str, float] = dict(NEUTRAL_POSE)
        self.velocities: Dict[str, float] = {jid: 0.0 for jid in JOINT_IDS}
        self.torques: Dict[str, float] = {jid: 0.0 for jid in JOINT_IDS}
        self.pd = JointPDController()
        self.engine = "mujoco" if HAS_MUJOCO else "python_kinematic"
        self.balance_enabled: bool = True
        self.balance_target_xy: Optional[Tuple[float, float]] = None

        self.model = None
        self.data = None
        sim_dir = os.path.dirname(__file__)
        mjcf_path = os.path.join(sim_dir, "aura_mk02.xml")
        if not os.path.exists(mjcf_path):
            mjcf_path = os.path.join(sim_dir, "aura_mk01.xml")
        if HAS_MUJOCO and os.path.exists(mjcf_path):
            self.model = mujoco.MjModel.from_xml_path(mjcf_path)
            self.data = mujoco.MjData(self.model)
            self.reset()

    def _clamp(self, jid: str, val: float) -> float:
        lo, hi = JOINT_LIMITS[jid]
        return max(lo, min(hi, float(val)))

    def _apply_initial_qpos(self) -> None:
        if self.model is None or self.data is None:
            return
        for jid, val in NEUTRAL_POSE.items():
            jid_idx = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, jid)
            if jid_idx >= 0:
                self.data.qpos[self.model.jnt_qposadr[jid_idx]] = val
            act_name = f"act_{jid[2:]}" if jid.startswith("j_") else jid
            act_idx = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, act_name)
            if act_idx >= 0:
                self.data.ctrl[act_idx] = val

    def reset(self) -> Dict[str, Any]:
        self.sim_time = 0.0
        self._step_remainder = 0.0
        self.balance_target_xy = None
        self.targets = dict(NEUTRAL_POSE)
        self.angles = dict(NEUTRAL_POSE)
        self.velocities = {jid: 0.0 for jid in JOINT_IDS}
        self.torques = {jid: 0.0 for jid in JOINT_IDS}
        if self.model is not None and self.data is not None:
            mujoco.mj_resetData(self.model, self.data)
            self._apply_initial_qpos()
            mujoco.mj_forward(self.model, self.data)
        return self.get_state_payload(physics_hz=60)

    def set_targets(self, new_targets: Dict[str, float]) -> None:
        for jid, val in new_targets.items():
            if jid in self.targets and isinstance(val, (int, float)) and math.isfinite(val):
                self.targets[jid] = self._clamp(jid, val)

    def step(self, dt: float = 1.0 / 60.0) -> Dict[str, float]:
        safe_dt = max(1e-4, min(0.05, dt))
        if self.model is not None and self.data is not None:
            model_dt = max(1e-4, float(self.model.opt.timestep))
            # Carry fractional time across control frames (e.g. 60 Hz over 500 Hz).
            requested = safe_dt + self._step_remainder
            n_substeps = round(requested / model_dt)
            self._step_remainder = requested - n_substeps * model_dt

            for _ in range(n_substeps):
                # Active standing balance feedback trim relative to foot support center (negative feedback)
                ankle_pitch_trim = 0.0
                ankle_roll_trim = 0.0
                hip_pitch_trim = 0.0
                if self.balance_enabled:
                    pelvis_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "link_pelvis")
                    l_geom = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, "l_foot_geom")
                    r_geom = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, "r_foot_geom")
                    if pelvis_id >= 0 and l_geom >= 0 and r_geom >= 0:
                        com_mj = self.data.subtree_com[pelvis_id]
                        foot_cx = 0.5 * (float(self.data.geom_xpos[l_geom][0]) + float(self.data.geom_xpos[r_geom][0]))
                        foot_cy = 0.5 * (float(self.data.geom_xpos[l_geom][1]) + float(self.data.geom_xpos[r_geom][1]))
                        if self.balance_target_xy is not None:
                            ref_x, ref_y = float(self.balance_target_xy[0]), float(self.balance_target_xy[1])
                        else:
                            ref_x, ref_y = foot_cx, foot_cy + 0.017
                        err_x = float(com_mj[0]) - ref_x
                        err_y = float(com_mj[1]) - ref_y
                        pelvis_vel = self.data.qvel[3:6]  # angular vel [wx, wy, wz]
                        # +X rotation pitches backward (+Y in MJCF); err_y < 0 (forward lean) -> positive trim
                        ankle_pitch_trim = max(-0.26, min(0.26, -2.5 * err_y + 0.25 * float(pelvis_vel[0])))
                        ankle_roll_trim = max(-0.24, min(0.24, -2.4 * err_x + 0.22 * float(pelvis_vel[1])))
                        hip_pitch_trim = 0.0

                for jid in JOINT_IDS:
                    act_name = f"act_{jid[2:]}" if jid.startswith("j_") else jid
                    act_idx = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, act_name)
                    if act_idx >= 0:
                        tgt = self.targets.get(jid, 0.0)
                        if jid in ("j_l_ankle_pitch", "j_r_ankle_pitch"):
                            tgt = self._clamp(jid, tgt + ankle_pitch_trim)
                        elif jid in ("j_l_ankle_roll", "j_r_ankle_roll"):
                            tgt = self._clamp(jid, tgt + ankle_roll_trim)
                        elif jid in ("j_l_hip_pitch", "j_r_hip_pitch"):
                            tgt = self._clamp(jid, tgt + hip_pitch_trim)
                        self.data.ctrl[act_idx] = tgt

                mujoco.mj_step(self.model, self.data)

            self.sim_time = float(self.data.time)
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
            self.sim_time += safe_dt
            prev = dict(self.angles)
            self.angles = self.pd.step_kinematic(self.targets, self.angles, safe_dt, JOINT_LIMITS)
            for jid in JOINT_IDS:
                vel = (self.angles[jid] - prev[jid]) / safe_dt
                self.velocities[jid] = vel
                self.torques[jid] = self.pd.compute_torque(self.targets[jid], self.angles[jid], vel)
        return self.angles

    def get_state_payload(self, physics_hz: int = 60) -> Dict[str, Any]:
        foot_contacts = {"left": True, "right": True}
        foot_forces = {"left": 318.8, "right": 318.8}
        com_three = [0.0, 0.94, 0.01]
        root_pos_offset = [0.0, 0.0, 0.0]
        root_quat = [0.0, 0.0, 0.0, 1.0]
        cube_three = [-0.20, 0.785, 0.43]
        fall_detected = False

        if self.model is not None and self.data is not None:
            l_geom = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, "l_foot_geom")
            r_geom = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, "r_foot_geom")
            lf_force = 0.0
            rf_force = 0.0
            import numpy as _np  # local lightweight import only when MuJoCo active

            c_force = _np.zeros(6, dtype=_np.float64)
            for ci in range(int(self.data.ncon)):
                con = self.data.contact[ci]
                if con.geom1 == l_geom or con.geom2 == l_geom:
                    mujoco.mj_contactForce(self.model, self.data, ci, c_force)
                    lf_force += abs(float(c_force[0]))
                if con.geom1 == r_geom or con.geom2 == r_geom:
                    mujoco.mj_contactForce(self.model, self.data, ci, c_force)
                    rf_force += abs(float(c_force[0]))

            foot_forces["left"] = round(lf_force, 2)
            foot_forces["right"] = round(rf_force, 2)
            foot_contacts["left"] = lf_force > 1.0
            foot_contacts["right"] = rf_force > 1.0

            pelvis_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "link_pelvis")
            if pelvis_id >= 0:
                p_mj = self.data.xpos[pelvis_id]
                root_pos_offset = [float(p_mj[0]), float(p_mj[2] - 0.910), float(-p_mj[1])]
                q_mj = self.data.xquat[pelvis_id]
                root_quat = _mjcf_quat_to_threejs((q_mj[0], q_mj[1], q_mj[2], q_mj[3]))
                c = self.data.subtree_com[pelvis_id]
                com_three = [float(c[0]), float(c[2]), float(-c[1])]
                w, qx, qy, qz = [float(v) for v in q_mj]
                sinp = max(-1.0, min(1.0, 2.0 * (w * qy - qz * qx)))
                pelvis_roll_y = math.asin(sinp)
                pelvis_pitch_x = math.atan2(2.0 * (w * qx + qy * qz), 1.0 - 2.0 * (qx * qx + qy * qy))
                fall_detected = (
                    float(p_mj[2]) < 0.68
                    or abs(pelvis_pitch_x) > 0.50
                    or abs(pelvis_roll_y) > 0.50
                )

            cube_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "obj_red_cube")
            if cube_id >= 0:
                cp = self.data.xpos[cube_id]
                cube_three = [float(cp[0]), float(cp[2]), float(-cp[1])]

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
            "footForcesN": foot_forces,
            "comWorld": com_three,
            "rootPosition": root_pos_offset,
            "rootQuaternion": root_quat,
            "cubePosition": cube_three,
            "fallDetected": fall_detected,
        }
