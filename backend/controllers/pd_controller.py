"""Clamped PD joint controller matching frontend AURA MK-02 joint IDs & limits."""

from typing import Dict, Tuple


class JointPDController:
    def __init__(self, kp: float = 120.0, kd: float = 12.0) -> None:
        self.kp = kp
        self.kd = kd

    def compute_torque(
        self, target: float, current: float, velocity: float, limit: float = 180.0
    ) -> float:
        raw = self.kp * (target - current) - self.kd * velocity
        return max(-limit, min(limit, raw))

    def step_kinematic(
        self,
        targets: Dict[str, float],
        current: Dict[str, float],
        dt: float,
        limits: Dict[str, Tuple[float, float]] | None = None,
        alpha: float = 10.0,
    ) -> Dict[str, float]:
        rate = min(1.0, alpha * dt)
        out: Dict[str, float] = {}
        for k, cur in current.items():
            tgt = targets.get(k, cur)
            nxt = cur + (tgt - cur) * rate
            if limits and k in limits:
                lo, hi = limits[k]
                nxt = max(lo, min(hi, nxt))
            out[k] = nxt
        return out
