"""PD joint controller mapping frontend joint IDs and actuator limits."""

from typing import Dict


class JointPDController:
    def __init__(self, kp: float = 120.0, kd: float = 12.0) -> None:
        self.kp = kp
        self.kd = kd

    def compute_torque(self, target: float, current: float, velocity: float, limit: float = 180.0) -> float:
        raw = self.kp * (target - current) - self.kd * velocity
        return max(-limit, min(limit, raw))

    def step_kinematic(
        self, targets: Dict[str, float], current: Dict[str, float], dt: float, alpha: float = 10.0
    ) -> Dict[str, float]:
        rate = min(1.0, alpha * dt)
        out: Dict[str, float] = {}
        for k, cur in current.items():
            tgt = targets.get(k, cur)
            out[k] = cur + (tgt - cur) * rate
        return out
