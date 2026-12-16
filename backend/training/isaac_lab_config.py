"""
NVIDIA Isaac Lab compatible task configuration builder for AURA MK-02.
Generates structured JSON schemas referencing exact 35-DOF joint names, links, and reward terms
without fabricating running Isaac Lab GPU simulation state.
"""

from typing import Any, Dict
from backend.simulation.mujoco_runner import JOINT_IDS


def build_isaac_lab_task_config(task_name: str = "AuraReach-v0") -> Dict[str, Any]:
    return {
        "schema": "aura.isaac_lab_task_cfg.v1",
        "robot": "AURA MK-02",
        "mjcf_asset": "backend/simulation/aura_mk02.xml",
        "task_id": task_name,
        "decimation": 2,
        "episode_length_s": 8.0,
        "dt": 1.0 / 120.0,
        "action_space": len(JOINT_IDS),
        "observation_space": len(JOINT_IDS) * 2 + 9,
        "joint_ids": JOINT_IDS,
        "reward_terms": {
            "tracking_distance_weight": -2.0,
            "upright_orientation_weight": 0.5,
            "action_rate_penalty": -0.01,
            "fall_termination_penalty": -10.0,
        },
        "terminations": {
            "pelvis_min_height_m": 0.42,
            "max_tilt_deg": 48.0,
        },
        "status": "config_ready_requires_external_isaac_lab_runtime",
    }
