"""
Repeatable Phase 10 research benchmark comparing:
1. Unassisted MuJoCo Baseline (no active balance trim)
2. Active MuJoCo PD Standing Balance Controller (30s stability)
3. Trained Stable-Baselines3 PPO Policies (standing_balance, controlled_stepping, arm_reaching)

Outputs real measured JSON & CSV into backend/training/checkpoints/.
"""

import csv
import json
import os
import time
from typing import Any, Dict, List

from backend.simulation.mujoco_runner import AuraSimulationRunner
from backend.training.sb3_trainer import CHECKPOINTS_DIR, SB3TrainingManager


def eval_standing_controller(balance_enabled: bool, duration_s: float = 30.0) -> Dict[str, Any]:
    runner = AuraSimulationRunner()
    runner.balance_enabled = balance_enabled
    runner.reset()
    steps = int(duration_s * 60)
    t0 = time.perf_counter()
    stood_s = 0.0
    fell = False
    for _ in range(steps):
        runner.step(1.0 / 60.0)
        st = runner.get_state_payload(60)
        if st["fallDetected"]:
            fell = True
            stood_s = float(st["simTime"])
            break
        stood_s = float(st["simTime"])
    wall_s = time.perf_counter() - t0
    final_st = runner.get_state_payload(60)
    return {
        "controller": "MuJoCo Active PD Balance" if balance_enabled else "MuJoCo Unassisted Baseline",
        "standing_duration_s": round(stood_s, 2),
        "fall_rate": 1.0 if fell else 0.0,
        "walk_distance_m": round(abs(final_st["rootPosition"][2]), 4),
        "vel_tracking_error_mps": 0.0,
        "ee_accuracy_m": "N/A",
        "task_success_rate": 0.0 if fell else 1.0,
        "sim_fps": round(steps / max(1e-4, wall_s), 1),
    }


def run_sb3_experiment(mgr: SB3TrainingManager, task: str, timesteps: int = 1024) -> Dict[str, Any]:
    t0 = time.perf_counter()
    mgr.start(task=task, total_timesteps=timesteps, learning_rate=3e-4, batch_size=64, seed=42, max_steps=128)  # type: ignore[arg-type]
    while mgr.status == "training":
        time.sleep(0.1)
    train_s = time.perf_counter() - t0
    ev = mgr.evaluate(task=task, n_episodes=3, max_steps=100)  # type: ignore[arg-type]
    return {
        "controller": f"SB3 PPO ({task})",
        "standing_duration_s": round(mgr.mean_ep_len / 50.0, 2),
        "fall_rate": round(float(ev.get("evalFallCount", 0)) / 3.0, 3),
        "walk_distance_m": 0.0,
        "vel_tracking_error_mps": "N/A",
        "ee_accuracy_m": ev.get("evalMeanEeErrorM", "N/A"),
        "task_success_rate": ev.get("evalSuccessRate", 0.0),
        "eval_mean_reward": ev.get("evalMeanReward", 0.0),
        "train_wall_s": round(train_s, 2),
        "checkpoint": ev.get("checkpoint"),
    }


def main() -> None:
    os.makedirs(CHECKPOINTS_DIR, exist_ok=True)
    mgr = SB3TrainingManager()
    rows: List[Dict[str, Any]] = [
        eval_standing_controller(balance_enabled=False, duration_s=30.0),
        eval_standing_controller(balance_enabled=True, duration_s=30.0),
        run_sb3_experiment(mgr, "standing_balance", timesteps=512),
        run_sb3_experiment(mgr, "controlled_stepping", timesteps=512),
        run_sb3_experiment(mgr, "arm_reaching", timesteps=512),
    ]

    json_path = os.path.join(CHECKPOINTS_DIR, "mk05_benchmark_results.json")
    with open(json_path, "w", encoding="utf-8") as f:
        json.dump(rows, f, indent=2)

    csv_path = os.path.join(CHECKPOINTS_DIR, "mk05_benchmark_results.csv")
    fieldnames = sorted({k for r in rows for k in r.keys()})
    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)

    print(json.dumps(rows, indent=2))


if __name__ == "__main__":
    main()
