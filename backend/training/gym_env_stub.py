"""
Gymnasium / PyTorch / NVIDIA Isaac Lab interface specification stub for future RL training.
Clearly marked as an integration interface; does not run unimplemented RL loops.
"""

from dataclasses import dataclass
from typing import Dict, Tuple


@dataclass
class AuraRlConfig:
    model_path: str = "backend/simulation/aura_mk01.xml"
    control_hz: int = 50
    action_dim: int = 31
    observation_dim: int = 68  # 31 qpos + 31 qvel + 3 torso orient + 3 target pos


class AuraReachEnvInterface:
    """Reference environment API compatible with Gymnasium / MuJoCo / Isaac Lab."""

    def __init__(self, config: AuraRlConfig | None = None) -> None:
        self.config = config or AuraRlConfig()

    def describe(self) -> Dict[str, object]:
        return {
            "robot": "AURA MK-01",
            "status": "interface_ready_not_trained",
            "action_dim": self.config.action_dim,
            "observation_dim": self.config.observation_dim,
            "compatible_frameworks": ["MuJoCo", "Gymnasium", "PyTorch", "NVIDIA Isaac Lab"],
        }

    def compute_reach_reward(
        self, ee_pos: Tuple[float, float, float], target_pos: Tuple[float, float, float]
    ) -> float:
        dist = sum((a - b) ** 2 for a, b in zip(ee_pos, target_pos)) ** 0.5
        return -dist
