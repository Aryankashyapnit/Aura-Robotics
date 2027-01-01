"""
MK-10 Section 3: Contact-Aware Unified Robot State Estimator.
Computes live MuJoCo ground truth and sensor-filtered state estimates:
  - COM position and velocity (via mj_subtreeVel / pelvis subtree)
  - Torso orientation (quaternion + RPY) and angular velocity
  - Joint positions, velocities, and actuator effort / saturation
  - Foot contact locations, normal forces, 6D contact wrench, COP, Support Polygon, Capture Point
"""

from __future__ import annotations

import math
from typing import Any, Dict, List, Optional

import mujoco  # type: ignore
import numpy as np

from backend.simulation.mujoco_runner import JOINT_IDS


def _quat_to_rpy(wxyz: np.ndarray) -> List[float]:
    w, x, y, z = [float(v) for v in wxyz]
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return [roll, pitch, yaw]


class ContactAwareStateEstimator:
    def __init__(self, sensor_noise_std: float = 0.0) -> None:
        self.sensor_noise_std = sensor_noise_std
        self._rng = np.random.default_rng(1010)
        self._prev_com: Optional[np.ndarray] = None
        self._com_vel_filt = np.zeros(3, dtype=np.float64)

    def reset(self) -> None:
        self._prev_com = None
        self._com_vel_filt[:] = 0.0

    def estimate(self, model: Any, data: Any, dt: float = 1.0 / 60.0) -> Dict[str, Any]:
        pelvis_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "link_pelvis")
        torso_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "link_torso")
        l_geom = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "l_foot_geom")
        r_geom = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "r_foot_geom")

        # Ground-truth COM & velocity
        com_gt = data.subtree_com[pelvis_id].copy() if pelvis_id >= 0 else np.array([0.0, 0.0, 0.94])
        if self._prev_com is None:
            raw_vel = data.qvel[0:3].copy()
        else:
            raw_vel = (com_gt - self._prev_com) / max(1e-4, dt)
        self._prev_com = com_gt.copy()
        self._com_vel_filt = 0.65 * self._com_vel_filt + 0.35 * raw_vel

        # Optional sensor noise for estimated state
        noise = self._rng.normal(0.0, self.sensor_noise_std, 3) if self.sensor_noise_std > 0 else np.zeros(3)
        com_est = com_gt + noise

        torso_quat = data.xquat[torso_id].copy() if torso_id >= 0 else np.array([1.0, 0.0, 0.0, 0.0])
        torso_rpy = _quat_to_rpy(torso_quat)
        ang_vel = data.qvel[3:6].copy()

        # Joint states & actuator effort
        joint_pos: Dict[str, float] = {}
        joint_vel: Dict[str, float] = {}
        for jid in JOINT_IDS:
            ji = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, jid)
            if ji >= 0:
                joint_pos[jid] = float(data.qpos[int(model.jnt_qposadr[ji])])
                joint_vel[jid] = float(data.qvel[int(model.jnt_dofadr[ji])])

        act_forces = np.abs(data.actuator_force.copy()) if model.nu > 0 else np.zeros(1)
        effort_norm = float(np.linalg.norm(act_forces))
        sat_count = 0
        for ai in range(int(model.nu)):
            if model.actuator_ctrllimited[ai]:
                lo, hi = model.actuator_ctrlrange[ai]
                if data.ctrl[ai] <= lo + 1e-4 or data.ctrl[ai] >= hi - 1e-4:
                    sat_count += 1

        # Contact forces & 6D contact wrench
        c_force = np.zeros(6, dtype=np.float64)
        l_wrench = np.zeros(6, dtype=np.float64)
        r_wrench = np.zeros(6, dtype=np.float64)
        l_fn = 0.0
        r_fn = 0.0
        cop_acc = np.zeros(2, dtype=np.float64)
        total_fn = 0.0

        for ci in range(int(data.ncon)):
            con = data.contact[ci]
            is_l = con.geom1 == l_geom or con.geom2 == l_geom
            is_r = con.geom1 == r_geom or con.geom2 == r_geom
            if not (is_l or is_r):
                continue
            mujoco.mj_contactForce(model, data, ci, c_force)
            fn = abs(float(c_force[0]))
            total_fn += fn
            cop_acc += fn * con.pos[:2]
            if is_l:
                l_fn += fn
                l_wrench += c_force
            if is_r:
                r_fn += fn
                r_wrench += c_force

        cop_xy = (cop_acc / total_fn).tolist() if total_fn > 1.0 else [float(com_gt[0]), float(com_gt[1])]

        l_pos = data.geom_xpos[l_geom].copy() if l_geom >= 0 else np.array([0.105, -0.028, 0.0375])
        r_pos = data.geom_xpos[r_geom].copy() if r_geom >= 0 else np.array([-0.105, -0.028, 0.0375])

        l_active = l_fn > 2.0
        r_active = r_fn > 2.0
        # Project each active box sole into world XY before taking the MPC bounds.
        sole_bounds = []
        for geom, active in ((l_geom, l_active), (r_geom, r_active)):
            if not active:
                continue
            rotation = data.geom_xmat[geom].reshape(3, 3)
            half_size = model.geom_size[geom]
            center = data.geom_xpos[geom, :2] - rotation[:2, 2] * half_size[2]
            extent = np.abs(rotation[:2, :2]) @ half_size[:2]
            sole_bounds.extend((center - extent, center + extent))

        if l_active and r_active:
            support_mode = "double"
        elif l_active:
            support_mode = "left_single"
        elif r_active:
            support_mode = "right_single"
        else:
            support_mode = "flight"

        if sole_bounds:
            lower = np.min(sole_bounds, axis=0)
            upper = np.max(sole_bounds, axis=0)
            poly = {
                "minX": round(float(lower[0]), 4),
                "maxX": round(float(upper[0]), 4),
                "minY": round(float(lower[1]), 4),
                "maxY": round(float(upper[1]), 4),
            }
        else:
            poly = {"minX": 0.0, "maxX": 0.0, "minY": 0.0, "maxY": 0.0}

        z_com = max(0.35, float(com_gt[2]))
        omega0 = math.sqrt(9.81 / z_com)
        cp_xy = [
            float(com_gt[0] + self._com_vel_filt[0] / omega0),
            float(com_gt[1] + self._com_vel_filt[1] / omega0),
        ]

        # Signed distance to support polygon boundary (positive = inside)
        margin_x = min(cp_xy[0] - poly["minX"], poly["maxX"] - cp_xy[0]) if sole_bounds else -1.0
        margin_y = min(cp_xy[1] - poly["minY"], poly["maxY"] - cp_xy[1]) if sole_bounds else -1.0
        stability_margin = round(min(margin_x, margin_y), 4)

        return {
            "source": "mujoco_ground_truth" if self.sensor_noise_std == 0.0 else "sensor_filtered_estimate",
            "groundTruth": {
                "comPosMjcf": [round(float(v), 4) for v in com_gt],
                "comVelMjcf": [round(float(v), 4) for v in raw_vel],
            },
            "estimated": {
                "comPosMjcf": [round(float(v), 4) for v in com_est],
                "comVelMjcf": [round(float(v), 4) for v in self._com_vel_filt],
            },
            "torsoQuatWxyz": [round(float(v), 4) for v in torso_quat],
            "torsoRpyRad": [round(v, 4) for v in torso_rpy],
            "angularVelRadS": [round(float(v), 4) for v in ang_vel],
            "footLocationsMjcf": {
                "left": [round(float(v), 4) for v in l_pos],
                "right": [round(float(v), 4) for v in r_pos],
            },
            "footContacts": {"left": l_active, "right": r_active},
            "groundReactionForcesN": {"left": round(l_fn, 2), "right": round(r_fn, 2), "total": round(total_fn, 2)},
            "contactWrench": {
                "left": [round(float(v), 2) for v in l_wrench],
                "right": [round(float(v), 2) for v in r_wrench],
            },
            "copXy": [round(float(v), 4) for v in cop_xy],
            "supportMode": support_mode,
            "supportPolygon": poly,
            "capturePointXy": [round(v, 4) for v in cp_xy],
            "stabilityMarginM": stability_margin,
            "actuatorEffortNorm": round(effort_norm, 2),
            "actuatorSaturationCount": sat_count,
            "jointPositions": joint_pos,
            "jointVelocities": joint_vel,
        }
