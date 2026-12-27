"""
MK-10 Section 5: OSQP-Based Linear Inverted Pendulum Model Predictive Control (MPC).
Solves a receding-horizon quadratic program (QP) over horizon N for ZMP trajectories
subject to time-varying support polygon contact constraints, with solver time limits,
feasibility checks, safe capture-point fallback, and measured solver latency.
"""

from __future__ import annotations

import time
from typing import Any, Dict, List, Optional, Tuple

import numpy as np
import osqp  # type: ignore
import scipy.sparse as sp  # type: ignore

from backend.controllers.lipm import LinearInvertedPendulum


class LipmMpcController:
    def __init__(
        self,
        horizon: int = 14,
        dt: float = 0.04,
        com_height_m: float = 0.93,
        w_pos: float = 18.0,
        w_vel: float = 4.5,
        w_zmp: float = 1.2,
        w_smooth: float = 8.0,
        time_limit_s: float = 0.010,
    ) -> None:
        self.horizon = max(4, int(horizon))
        self.dt = float(dt)
        self.lipm = LinearInvertedPendulum(com_height_m=com_height_m)
        self.w_pos = w_pos
        self.w_vel = w_vel
        self.w_zmp = w_zmp
        self.w_smooth = w_smooth
        self.time_limit_s = time_limit_s

        # Precompute condensed LIPM prediction matrices for 1 axis:
        # X_pos = S_px * x0 + S_pu * U_p
        # X_vel = S_vx * x0 + S_vu * U_p
        N = self.horizon
        a, b = self.lipm.discrete_matrices(self.dt)
        self._S_px = np.zeros((N, 2), dtype=np.float64)
        self._S_vx = np.zeros((N, 2), dtype=np.float64)
        self._S_pu = np.zeros((N, N), dtype=np.float64)
        self._S_vu = np.zeros((N, N), dtype=np.float64)

        a_pow = np.eye(2, dtype=np.float64)
        for i in range(N):
            a_pow = a @ a_pow
            self._S_px[i, :] = a_pow[0, :]
            self._S_vx[i, :] = a_pow[1, :]
            for j in range(i + 1):
                # impulse response A^(i-j) B
                ap = np.linalg.matrix_power(a, i - j)
                col = ap @ b
                self._S_pu[i, j] = col[0]
                self._S_vu[i, j] = col[1]

        # Smoothness difference matrix D (N-1 x N)
        D = np.zeros((N - 1, N), dtype=np.float64)
        for i in range(N - 1):
            D[i, i] = -1.0
            D[i, i + 1] = 1.0
        self._D = D

        # Constant Hessian H_1d for 1 axis
        H_1d = (
            self.w_pos * (self._S_pu.T @ self._S_pu)
            + self.w_vel * (self._S_vu.T @ self._S_vu)
            + self.w_zmp * np.eye(N, dtype=np.float64)
            + self.w_smooth * (D.T @ D)
        )
        H_1d = 0.5 * (H_1d + H_1d.T)
        self._H_full = sp.block_diag([sp.csc_matrix(H_1d), sp.csc_matrix(H_1d)], format="csc")
        self._A_eye = sp.eye(2 * N, format="csc")

        self._prob = osqp.OSQP()
        self._prob.setup(
            P=self._H_full,
            q=np.zeros(2 * N, dtype=np.float64),
            A=self._A_eye,
            l=-np.ones(2 * N, dtype=np.float64),
            u=np.ones(2 * N, dtype=np.float64),
            verbose=False,
            warm_starting=True,
            time_limit=self.time_limit_s,
            max_iter=200,
            eps_abs=1e-4,
            eps_rel=1e-4,
        )

        self.last_solve_ms: float = 0.0
        self.last_status: str = "init"
        self.fallback_count: int = 0
        self.solve_count: int = 0

    def solve(
        self,
        com_xy: np.ndarray,
        vel_xy: np.ndarray,
        com_ref_seq: np.ndarray,
        vel_ref_seq: np.ndarray,
        zmp_ref_seq: np.ndarray,
        zmp_bounds_xy: List[Tuple[float, float, float, float]],
    ) -> Dict[str, Any]:
        """
        Solves receding-horizon MPC for next ZMP reference and predicted COM trajectory.
        zmp_bounds_xy: list of N tuples (min_x, max_x, min_y, max_y).
        """
        t0 = time.perf_counter()
        N = self.horizon
        sx0 = np.array([float(com_xy[0]), float(vel_xy[0])], dtype=np.float64)
        sy0 = np.array([float(com_xy[1]), float(vel_xy[1])], dtype=np.float64)

        # Linear cost terms q_x, q_y
        err_px0 = self._S_px @ sx0 - com_ref_seq[:N, 0]
        err_vx0 = self._S_vx @ sx0 - vel_ref_seq[:N, 0]
        q_x = (
            self.w_pos * (self._S_pu.T @ err_px0)
            + self.w_vel * (self._S_vu.T @ err_vx0)
            - self.w_zmp * zmp_ref_seq[:N, 0]
        )

        err_py0 = self._S_px @ sy0 - com_ref_seq[:N, 1]
        err_vy0 = self._S_vx @ sy0 - vel_ref_seq[:N, 1]
        q_y = (
            self.w_pos * (self._S_pu.T @ err_py0)
            + self.w_vel * (self._S_vu.T @ err_vy0)
            - self.w_zmp * zmp_ref_seq[:N, 1]
        )
        q_vec = np.concatenate([q_x, q_y])

        lb = np.array([b[0] for b in zmp_bounds_xy[:N]] + [b[2] for b in zmp_bounds_xy[:N]], dtype=np.float64)
        ub = np.array([b[1] for b in zmp_bounds_xy[:N]] + [b[3] for b in zmp_bounds_xy[:N]], dtype=np.float64)
        # OSQP supports equality constraints. Preserve fixed and narrow support regions.
        ub = np.maximum(lb, ub)

        used_fallback = False
        status_str = "unknown"
        u_sol: Optional[np.ndarray] = None

        try:
            self._prob.update(q=q_vec, l=lb, u=ub)
            res = self._prob.solve()
            status_str = str(res.info.status)
            if (
                status_str in ("solved", "solved inaccurate")
                and res.x is not None
                and np.all(np.isfinite(res.x))
            ):
                # Solver tolerances can leave small violations. Project before prediction.
                u_sol = np.clip(np.asarray(res.x, dtype=np.float64), lb, ub)
            else:
                used_fallback = True
        except Exception as exc:
            status_str = f"solver_error:{exc}"
            used_fallback = True

        if used_fallback or u_sol is None:
            self.fallback_count += 1
            # Safe fallback: Capture-Point PD clamped inside current support polygon
            cp = self.lipm.capture_point(com_xy, vel_xy)
            ux = np.clip(np.full(N, cp[0]), lb[:N], ub[:N])
            uy = np.clip(np.full(N, cp[1]), lb[N:], ub[N:])
            u_sol = np.concatenate([ux, uy])

        u_x = u_sol[:N]
        u_y = u_sol[N:]
        pred_px = self._S_px @ sx0 + self._S_pu @ u_x
        pred_py = self._S_px @ sy0 + self._S_pu @ u_y
        pred_com = np.stack([pred_px, pred_py], axis=1)

        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        self.last_solve_ms = round(elapsed_ms, 3)
        self.last_status = status_str
        self.solve_count += 1

        return {
            "zmpCommandXy": [float(u_x[0]), float(u_y[0])],
            "zmpTrajectoryXy": np.stack([u_x, u_y], axis=1).tolist(),
            "predictedComTrajectoryXy": pred_com.tolist(),
            "solverStatus": status_str,
            "usedFallback": used_fallback,
            "solveTimeMs": self.last_solve_ms,
            "realtimeFeasible": elapsed_ms < (self.dt * 1000.0),
        }
