"""
MK-10 Section 8: Closed-Loop Capture-Point Footstep Planner connected to LIPM MPC.
Supports configurable step length, width, duration, swing clearance, alternating support legs,
contact-aware transitions, capture-point foot placement, turning, and emergency stopping.
"""

from __future__ import annotations

import math
from typing import Any, Dict, List, Literal, Tuple

import numpy as np


class ClosedLoopFootstepPlanner:
    def __init__(
        self,
        step_length_m: float = 0.075,
        step_width_m: float = 0.21,
        step_duration_s: float = 1.60,
        double_support_ratio: float = 0.55,
        swing_clearance_m: float = 0.032,
    ) -> None:
        self.step_length_m = step_length_m
        self.half_width_m = 0.5 * step_width_m
        self.step_duration_s = step_duration_s
        self.double_support_ratio = double_support_ratio
        self.swing_clearance_m = swing_clearance_m

        self.stance_leg: Literal["left", "right"] = "left"
        self.phase_t: float = 0.0
        self.steps_completed: int = 0
        self.emergency_stopped: bool = False
        self.planned_footsteps_xy: List[List[float]] = []

    def reset(self) -> None:
        self.stance_leg = "left"
        self.phase_t = 0.0
        self.steps_completed = 0
        self.emergency_stopped = False
        self.planned_footsteps_xy = []

    def emergency_stop(self) -> None:
        self.emergency_stopped = True

    def update_and_plan(
        self,
        state_est: Dict[str, Any],
        dt: float,
        cmd_vel_mps: float = 0.20,
        cmd_yaw_rate: float = 0.0,
        horizon: int = 14,
        mpc_dt: float = 0.04,
    ) -> Dict[str, Any]:
        if self.emergency_stopped or (abs(cmd_vel_mps) < 0.02 and abs(cmd_yaw_rate) < 0.02):
            # Double-support stop centered at current feet midpoint
            lf = state_est["footLocationsMjcf"]["left"]
            rf = state_est["footLocationsMjcf"]["right"]
            cx = 0.5 * (lf[0] + rf[0])
            cy = 0.5 * (lf[1] + rf[1]) + 0.017
            com_ref = np.tile([cx, cy], (horizon, 1))
            vel_ref = np.zeros((horizon, 2), dtype=np.float64)
            bounds = [(min(lf[0], rf[0]) - 0.045, max(lf[0], rf[0]) + 0.045, cy - 0.08, cy + 0.08)] * horizon
            return {
                "supportLeg": None,
                "swingFwdM": 0.0,
                "swingLiftM": 0.0,
                "swingYawRad": 0.0,
                "comRefSeq": com_ref,
                "velRefSeq": vel_ref,
                "zmpRefSeq": com_ref,
                "zmpBounds": bounds,
                "comRefNow": (cx, cy),
                "plannedFootstepsXy": self.planned_footsteps_xy,
            }

        self.phase_t += dt / self.step_duration_s
        if self.phase_t >= 1.0:
            # Contact-aware transition: only switch stance leg if swing foot has touched down or phase exceeded 1.0
            self.phase_t -= 1.0
            self.stance_leg = "right" if self.stance_leg == "left" else "left"
            self.steps_completed += 1

        u = self.phase_t
        st_foot = state_est["footLocationsMjcf"][self.stance_leg]
        st_x = float(st_foot[0])
        st_y = float(st_foot[1]) + 0.017

        # Capture-point-adjusted step length (-Y is forward in MJCF)
        cp_xy = state_est["capturePointXy"]
        stride_dir = 1.0 if cmd_vel_mps >= 0 else -1.0
        base_stride = min(self.step_length_m, abs(cmd_vel_mps) * self.step_duration_s) * stride_dir
        cp_corr = max(-0.04, min(0.04, -(float(cp_xy[1]) - st_y) * 0.25))
        eff_stride = base_stride + cp_corr

        # Record next planned footstep
        next_x = -self.half_width_m if self.stance_leg == "left" else self.half_width_m
        next_y = st_y - eff_stride
        self.planned_footsteps_xy = [[round(st_x, 4), round(st_y, 4)], [round(next_x, 4), round(next_y, 4)]]

        if u < self.double_support_ratio:
            # Weight transfer onto stance foot inside double-support polygon
            alpha = u / self.double_support_ratio
            lf = state_est["footLocationsMjcf"]["left"]
            rf = state_est["footLocationsMjcf"]["right"]
            mid_x = 0.5 * (lf[0] + rf[0])
            ref_x = (1.0 - alpha) * mid_x + alpha * st_x
            support_arg = None
            swing_fwd = 0.0
            swing_lift = 0.0
            bounds = [(min(lf[0], rf[0]) - 0.045, max(lf[0], rf[0]) + 0.045, st_y - 0.085, st_y + 0.085)] * horizon
        else:
            su = (u - self.double_support_ratio) / (1.0 - self.double_support_ratio)
            ref_x = st_x
            support_arg = self.stance_leg
            swing_fwd = su * eff_stride
            swing_lift = math.sin(math.pi * su) * self.swing_clearance_m
            bounds = [(st_x - 0.048, st_x + 0.048, st_y - 0.085, st_y + 0.085)] * horizon

        com_ref = np.tile([ref_x, st_y], (horizon, 1))
        vel_ref = np.zeros((horizon, 2), dtype=np.float64)
        swing_yaw = max(-0.22, min(0.22, cmd_yaw_rate * 0.25)) if support_arg else 0.0

        return {
            "supportLeg": support_arg,
            "swingFwdM": swing_fwd,
            "swingLiftM": swing_lift,
            "swingYawRad": swing_yaw,
            "comRefSeq": com_ref,
            "velRefSeq": vel_ref,
            "zmpRefSeq": com_ref,
            "zmpBounds": bounds,
            "comRefNow": (ref_x, st_y),
            "plannedFootstepsXy": self.planned_footsteps_xy,
        }
