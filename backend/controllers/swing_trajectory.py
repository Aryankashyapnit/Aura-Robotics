"""
MK-11 Section 6: Smooth Quintic Polynomial Swing-Foot Trajectory Generator.
Guarantees C2 continuity (zero initial/final velocity and acceleration) to avoid
discontinuous joint targets and high landing impact impulses.
"""

from __future__ import annotations

import math
from typing import Tuple


def quintic_blend(tau: float) -> Tuple[float, float]:
    """Returns (s, ds_dtau) for tau in [0, 1]."""
    t = max(0.0, min(1.0, float(tau)))
    s = 10.0 * t**3 - 15.0 * t**4 + 6.0 * t**5
    ds = 30.0 * t**2 - 60.0 * t**3 + 30.0 * t**4
    return s, ds


def compute_swing_foot_target(
    tau: float,
    step_length_m: float,
    swing_height_m: float,
    phase: str = "SWING",
) -> Tuple[float, float]:
    """
    Returns (forward_offset_m, lift_height_m) with smooth quintic lift & descent.
    """
    s, _ = quintic_blend(tau)
    if phase == "SINGLE_SUPPORT":
        return 0.0, swing_height_m * min(1.0, s)
    if phase == "PRE_LANDING":
        return step_length_m, swing_height_m * (1.0 - s)
    if phase in ("TOUCHDOWN", "IMPACT_SETTLING", "LOAD_TRANSFER", "DOUBLE_SUPPORT_RECOVERY", "DOUBLE_SUPPORT"):
        return step_length_m, 0.0
    # Smooth bell-curve lift using sin(pi * s) + forward progress s
    lift = math.sin(math.pi * s) * swing_height_m
    fwd = s * step_length_m
    return fwd, lift
