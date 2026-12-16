"""
MK-06 Phase 3 & Phase 4 Training and Independent Evaluation Runner:
- Phase 3: Domain-randomized Robust Standing PPO (100 independent 30-second trials)
- Phase 4: Curriculum Learned Locomotion PPO (evaluated independently for walking distance & stability)
"""

from __future__ import annotations

import json
import os
import sys
import time
from typing import Any, Dict

import numpy as np
from stable_baselines3 import PPO

from backend.training.envs_mk06 import AuraCurriculumLocomotionEnv, AuraRobustStandingEnv
from backend.training.sb3_trainer import CHECKPOINTS_DIR


def run_phase3_robust_standing(train_steps: int = 8192, eval_episodes: int = 100) -> Dict[str, Any]:
    os.makedirs(CHECKPOINTS_DIR, exist_ok=True)
    train_env = AuraRobustStandingEnv(max_steps=300, enable_disturbance=True)
    t0 = time.perf_counter()
    model = PPO(
        "MlpPolicy",
        train_env,
        learning_rate=3e-4,
        n_steps=256,
        batch_size=64,
        seed=42,
        policy_kwargs={"net_arch": [64, 64], "log_std_init": -2.2},
        device="cpu",
        verbose=0,
    )
    model.learn(total_timesteps=train_steps, progress_bar=False)
    train_s = time.perf_counter() - t0
    ckpt_path = os.path.join(CHECKPOINTS_DIR, "sb3_ppo_robust_standing.zip")
    model.save(ckpt_path)

    eval_env = AuraRobustStandingEnv(max_steps=1500, enable_disturbance=True)
    successes = 0
    falls = 0
    durations: list[float] = []
    tilts_deg: list[float] = []
    slides_mps: list[float] = []
    torques_nm: list[float] = []

    t_eval = time.perf_counter()
    for ep in range(eval_episodes):
        obs, _ = eval_env.reset(seed=5000 + ep)
        ep_tilts = []
        ep_slides = []
        ep_torques = []
        last_sim_t = 0.0
        fell = False
        won = False
        for _ in range(1500):
            action, _ = model.predict(obs, deterministic=True)
            obs, _, term, trunc, info = eval_env.step(action)
            last_sim_t = float(info["simTime"])
            ep_tilts.append(float(info["torso_tilt_deg"]))
            ep_slides.append(float(info["foot_slide_mps"]))
            ep_torques.append(float(info["mean_torque_nm"]))
            if info["fall"]:
                fell = True
            if info["is_success"]:
                won = True
            if term or trunc:
                break
        if won:
            successes += 1
        if fell:
            falls += 1
        durations.append(last_sim_t)
        tilts_deg.append(float(np.mean(ep_tilts)) if ep_tilts else 0.0)
        slides_mps.append(float(np.mean(ep_slides)) if ep_slides else 0.0)
        torques_nm.append(float(np.mean(ep_torques)) if ep_torques else 0.0)

    eval_s = time.perf_counter() - t_eval
    res = {
        "phase": "phase3_robust_standing",
        "train_steps": train_steps,
        "train_wall_s": round(train_s, 2),
        "eval_episodes": eval_episodes,
        "eval_wall_s": round(eval_s, 2),
        "success_count": successes,
        "fall_count": falls,
        "success_rate": round(successes / eval_episodes, 3),
        "mean_standing_duration_s": round(float(np.mean(durations)), 2),
        "mean_torso_tilt_deg": round(float(np.mean(tilts_deg)), 3),
        "mean_foot_slide_mps": round(float(np.mean(slides_mps)), 4),
        "mean_torque_nm": round(float(np.mean(torques_nm)), 2),
        "checkpoint": ckpt_path,
    }
    return res


def run_phase4_locomotion(train_steps: int = 6144, eval_episodes: int = 5) -> Dict[str, Any]:
    os.makedirs(CHECKPOINTS_DIR, exist_ok=True)
    train_env = AuraCurriculumLocomotionEnv(stage=5, target_vel_mps=0.35, max_steps=450)
    t0 = time.perf_counter()
    model = PPO(
        "MlpPolicy",
        train_env,
        learning_rate=3e-4,
        n_steps=256,
        batch_size=64,
        seed=42,
        policy_kwargs={"net_arch": [128, 128]},
        device="cpu",
        verbose=0,
    )
    model.learn(total_timesteps=train_steps, progress_bar=False)
    train_s = time.perf_counter() - t0
    ckpt_path = os.path.join(CHECKPOINTS_DIR, "sb3_ppo_locomotion.zip")
    model.save(ckpt_path)

    eval_env = AuraCurriculumLocomotionEnv(stage=5, target_vel_mps=0.35, max_steps=500)
    dists: list[float] = []
    vel_errs: list[float] = []
    falls = 0
    successes = 0
    for ep in range(eval_episodes):
        obs, _ = eval_env.reset(seed=7000 + ep)
        last_dist = 0.0
        ep_verr = []
        fell = False
        for _ in range(500):
            action, _ = model.predict(obs, deterministic=True)
            obs, _, term, trunc, info = eval_env.step(action)
            last_dist = float(info["walk_distance_m"])
            ep_verr.append(float(info["vel_err_mps"]))
            if info["fall"]:
                fell = True
            if term or trunc:
                break
        if fell:
            falls += 1
        if (not fell) and last_dist >= 2.0:
            successes += 1
        dists.append(last_dist)
        vel_errs.append(float(np.mean(ep_verr)) if ep_verr else 0.0)

    return {
        "phase": "phase4_learned_locomotion",
        "train_steps": train_steps,
        "train_wall_s": round(train_s, 2),
        "eval_episodes": eval_episodes,
        "success_count": successes,
        "fall_count": falls,
        "mean_walk_distance_m": round(float(np.mean(dists)), 3),
        "max_walk_distance_m": round(float(np.max(dists)), 3),
        "mean_vel_err_mps": round(float(np.mean(vel_errs)), 3),
        "checkpoint": ckpt_path,
    }


if __name__ == "__main__":
    mode = sys.argv[1] if len(sys.argv) > 1 else "all"
    out: Dict[str, Any] = {}
    if mode in ("all", "standing"):
        out["phase3"] = run_phase3_robust_standing()
    if mode in ("all", "locomotion"):
        out["phase4"] = run_phase4_locomotion()
    out_path = os.path.join(CHECKPOINTS_DIR, "mk06_rl_results.json")
    with open(out_path, "w", encoding="utf-8") as f:
        json.dump(out, f, indent=2)
    print(json.dumps(out, indent=2))
