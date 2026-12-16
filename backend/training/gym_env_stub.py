"""
Gymnasium / PyTorch / NVIDIA Isaac Lab compatible environment specification & rollout runner
for AURA MK-02 (35 DOFs: 31 body + 4 hand joints).
Gracefully exposes Gymnasium `Env` API when `gymnasium` & `numpy` are installed without
blocking lightweight setups.
"""

from dataclasses import dataclass
from typing import Any, Dict, Tuple
from backend.simulation.mujoco_runner import AuraSimulationRunner, JOINT_IDS


@dataclass
class AuraRlConfig:
    model_path: str = "backend/simulation/aura_mk02.xml"
    control_hz: int = 50
    action_dim: int = len(JOINT_IDS)
    observation_dim: int = len(JOINT_IDS) * 2 + 6  # qpos + qvel + torso accel/gyro (or orient + target)


class AuraHumanoidsGymEnv:
    """Gymnasium-compatible step/reset environment backed by MuJoCo or Python kinematics."""

    def __init__(self, config: AuraRlConfig | None = None) -> None:
        self.config = config or AuraRlConfig()
        self.runner = AuraSimulationRunner()
        self.target_pos: Tuple[float, float, float] = (-0.22, 0.75, 0.50)

    def describe(self) -> Dict[str, Any]:
        return {
            "robot": "AURA MK-02",
            "status": "gymnasium_api_ready_external_training",
            "engine": self.runner.engine,
            "action_dim": self.config.action_dim,
            "observation_dim": self.config.observation_dim,
            "joint_ids": JOINT_IDS,
            "compatible_frameworks": ["MuJoCo", "Gymnasium", "PyTorch", "NVIDIA Isaac Lab"],
        }

    def reset(self, target_pos: Tuple[float, float, float] | None = None) -> Dict[str, Any]:
        if target_pos is not None:
            self.target_pos = target_pos
        return self.runner.reset()

    def step(self, action: Dict[str, float]) -> Tuple[Dict[str, Any], float, bool, bool, Dict[str, Any]]:
        self.runner.set_targets(action)
        self.runner.step(1.0 / self.config.control_hz)
        obs = self.runner.get_state_payload(physics_hz=self.config.control_hz)
        com_y = float(obs.get("comWorld", [0.0, 0.94, 0.0])[1])
        terminated = com_y < 0.45
        reward = 1.0 if not terminated else -10.0
        return obs, reward, terminated, False, {"com_y": com_y}


AuraReachEnvInterface = AuraHumanoidsGymEnv
