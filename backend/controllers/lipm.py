"""
MK-10 Section 4: Linear Inverted Pendulum Model (LIPM).
Models horizontal COM dynamics under constant COM height z_c and zero angular momentum:
    c_ddot = (g / z_c) * (c - p_zmp)
Valid within upright standing/stepping; documents assumptions when crouching or
performing large upper-body manipulation.
"""

from __future__ import annotations

import math
from typing import Any, Dict, List, Tuple

import numpy as np


class LinearInvertedPendulum:
    def __init__(self, com_height_m: float = 0.93, gravity: float = 9.81) -> None:
        self.com_height_m = max(0.35, float(com_height_m))
        self.gravity = float(gravity)
        self.omega0 = math.sqrt(self.gravity / self.com_height_m)

    def discrete_matrices(self, dt: float) -> Tuple[np.ndarray, np.ndarray]:
        """Exact ZOH discretization of [c, c_dot]' with ZMP input p."""
        w = self.omega0
        cw = math.cosh(w * dt)
        sw = math.sinh(w * dt)
        a = np.array([[cw, sw / w], [w * sw, cw]], dtype=np.float64)
        b = np.array([1.0 - cw, -w * sw], dtype=np.float64)
        return a, b

    def capture_point(self, com_xy: np.ndarray, vel_xy: np.ndarray) -> np.ndarray:
        return np.asarray(com_xy, dtype=np.float64) + np.asarray(vel_xy, dtype=np.float64) / self.omega0

    def predict_trajectory(
        self,
        com0_xy: np.ndarray,
        vel0_xy: np.ndarray,
        zmp_ref_seq: np.ndarray,
        dt: float,
    ) -> np.ndarray:
        """
        Rolls out LIPM over horizon N given zmp_ref_seq of shape (N, 2).
        Returns predicted COM positions of shape (N, 2).
        """
        a, b = self.discrete_matrices(dt)
        sx = np.array([float(com0_xy[0]), float(vel0_xy[0])], dtype=np.float64)
        sy = np.array([float(com0_xy[1]), float(vel0_xy[1])], dtype=np.float64)
        preds: List[List[float]] = []
        for k in range(len(zmp_ref_seq)):
            sx = a @ sx + b * float(zmp_ref_seq[k, 0])
            sy = a @ sy + b * float(zmp_ref_seq[k, 1])
            preds.append([float(sx[0]), float(sy[0])])
        return np.asarray(preds, dtype=np.float64)

    def validate_against_mujoco(
        self,
        actual_com_traj: np.ndarray,
        predicted_com_traj: np.ndarray,
        actual_z_heights: np.ndarray,
    ) -> Dict[str, Any]:
        err = np.linalg.norm(actual_com_traj[:, :2] - predicted_com_traj[:, :2], axis=1)
        z_dev = float(np.max(np.abs(actual_z_heights - self.com_height_m))) if len(actual_z_heights) else 0.0
        within_assumptions = z_dev <= 0.08
        return {
            "rmse_m": round(float(np.sqrt(np.mean(err * err))), 4),
            "max_error_m": round(float(np.max(err)), 4),
            "max_height_deviation_m": round(z_dev, 4),
            "within_lipm_assumptions": within_assumptions,
            "limitation_note": (
                "Valid constant-height LIPM regime"
                if within_assumptions
                else "Height deviation > 0.08m (crouch/manipulation); LIPM approximation degraded"
            ),
        }
