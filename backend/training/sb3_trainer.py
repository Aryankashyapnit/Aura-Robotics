"""
Real Stable-Baselines3 (PyTorch) PPO training, pause/resume/stop, evaluation,
and checkpoint deployment manager for AURA MK-05.
"""

from __future__ import annotations

import json
import os
import threading
import time
from typing import Any, Dict, List, Optional

import numpy as np
import psutil
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import BaseCallback

from backend.training.gym_env_stub import AuraHumanoidsGymEnv, AuraRlConfig, GymTaskId

CHECKPOINTS_DIR = os.path.join(os.path.dirname(__file__), "checkpoints")
os.makedirs(CHECKPOINTS_DIR, exist_ok=True)


class _AuraTrainingCallback(BaseCallback):
    def __init__(self, manager: "SB3TrainingManager") -> None:
        super().__init__(verbose=0)
        self.manager = manager
        self.ep_reward = 0.0
        self.ep_len = 0

    def _on_step(self) -> bool:
        while self.manager.paused and not self.manager.stop_requested:
            time.sleep(0.08)
        if self.manager.stop_requested:
            return False

        self.manager.timesteps = int(self.num_timesteps)
        rewards = self.locals.get("rewards")
        dones = self.locals.get("dones")
        infos = self.locals.get("infos")

        if rewards is not None and len(rewards) > 0:
            self.ep_reward += float(rewards[0])
            self.ep_len += 1

        if dones is not None and len(dones) > 0 and bool(dones[0]):
            self.manager.episode_count += 1
            if infos and len(infos) > 0 and bool(infos[0].get("fall", False)):
                self.manager.fall_count += 1
            self.manager.reward_history.append(
                {
                    "episode": self.manager.episode_count,
                    "timesteps": self.manager.timesteps,
                    "reward": round(self.ep_reward, 3),
                    "length": self.ep_len,
                }
            )
            if len(self.manager.reward_history) > 120:
                self.manager.reward_history = self.manager.reward_history[-120:]
            recent = self.manager.reward_history[-10:]
            self.manager.mean_reward = round(sum(r["reward"] for r in recent) / len(recent), 3)
            self.manager.mean_ep_len = round(sum(r["length"] for r in recent) / len(recent), 1)
            self.ep_reward = 0.0
            self.ep_len = 0

        return True


class SB3TrainingManager:
    def __init__(self) -> None:
        self.status: str = "idle"  # idle | training | paused | completed | stopped | error
        self.task: GymTaskId = "standing_balance"
        self.paused: bool = False
        self.stop_requested: bool = False
        self.episode_count: int = 0
        self.timesteps: int = 0
        self.target_timesteps: int = 2048
        self.mean_reward: float = 0.0
        self.mean_ep_len: float = 0.0
        self.fall_count: int = 0
        self.eval_success_rate: Optional[float] = None
        self.eval_mean_reward: Optional[float] = None
        self.eval_mean_ee_error_m: Optional[float] = None
        self.checkpoint_path: Optional[str] = None
        self.error_message: Optional[str] = None
        self.reward_history: List[Dict[str, Any]] = []
        self._lifecycle_lock = threading.Lock()
        self._thread: Optional[threading.Thread] = None
        self.deployed_model: Optional[PPO] = None
        self.deployed_task: Optional[GymTaskId] = None

    def list_checkpoints(self) -> List[Dict[str, Any]]:
        out: List[Dict[str, Any]] = []
        if not os.path.isdir(CHECKPOINTS_DIR):
            return out
        for fn in sorted(os.listdir(CHECKPOINTS_DIR)):
            if fn.endswith(".zip") or fn.endswith(".json"):
                fp = os.path.join(CHECKPOINTS_DIR, fn)
                out.append(
                    {
                        "name": fn,
                        "path": fp,
                        "sizeBytes": os.path.getsize(fp),
                        "kind": "sb3_ppo_zip" if fn.endswith(".zip") else "numpy_ppo_json",
                    }
                )
        return out

    def start(
        self,
        task: GymTaskId = "standing_balance",
        total_timesteps: int = 2048,
        learning_rate: float = 3e-4,
        batch_size: int = 64,
        seed: int = 42,
        max_steps: int = 128,
        resume_checkpoint: Optional[str] = None,
    ) -> Dict[str, Any]:
        def _worker() -> None:
            try:
                env = AuraHumanoidsGymEnv(AuraRlConfig(task=task, max_steps=max_steps))
                n_steps = min(max(64, batch_size * 2), max(64, self.target_timesteps))
                if resume_checkpoint and os.path.exists(resume_checkpoint) and resume_checkpoint.endswith(".zip"):
                    model = PPO.load(resume_checkpoint, env=env, device="cpu")
                else:
                    model = PPO(
                        "MlpPolicy",
                        env,
                        learning_rate=learning_rate,
                        n_steps=n_steps,
                        batch_size=min(batch_size, n_steps),
                        seed=seed,
                        device="cpu",
                        verbose=0,
                    )
                cb = _AuraTrainingCallback(self)
                model.learn(total_timesteps=self.target_timesteps, callback=cb, progress_bar=False)
                ckpt_name = f"sb3_ppo_{task}.zip"
                ckpt_path = os.path.join(CHECKPOINTS_DIR, ckpt_name)
                model.save(ckpt_path)
                meta_path = os.path.join(CHECKPOINTS_DIR, f"sb3_ppo_{task}_meta.json")
                with open(meta_path, "w", encoding="utf-8") as f:
                    json.dump(
                        {
                            "task": task,
                            "algorithm": "stable_baselines3_ppo",
                            "timesteps": self.timesteps,
                            "episodes": self.episode_count,
                            "mean_reward": self.mean_reward,
                            "fall_count": self.fall_count,
                            "learning_rate": learning_rate,
                            "batch_size": batch_size,
                            "seed": seed,
                        },
                        f,
                        indent=2,
                    )
                self.checkpoint_path = ckpt_path
                self.status = "stopped" if self.stop_requested else "completed"
            except Exception as exc:  # pragma: no cover
                self.error_message = str(exc)
                self.status = "error"

        # A paused worker or a worker still saving after stop() owns this state.
        with self._lifecycle_lock:
            if self._thread is not None and self._thread.is_alive():
                return self.get_status()

            self.task = task
            self.status = "training"
            self.paused = False
            self.stop_requested = False
            self.episode_count = 0
            self.timesteps = 0
            self.target_timesteps = max(128, int(total_timesteps))
            self.mean_reward = 0.0
            self.mean_ep_len = 0.0
            self.fall_count = 0
            self.error_message = None
            self.reward_history = []

            self._thread = threading.Thread(target=_worker, daemon=True)
            self._thread.start()
        return self.get_status()

    def pause(self) -> Dict[str, Any]:
        if self.status == "training":
            self.paused = True
            self.status = "paused"
        return self.get_status()

    def resume(self) -> Dict[str, Any]:
        if self.status == "paused":
            self.paused = False
            self.status = "training"
        return self.get_status()

    def stop(self) -> Dict[str, Any]:
        with self._lifecycle_lock:
            self.stop_requested = True
            self.paused = False
            if self._thread and self._thread.is_alive():
                self._thread.join(timeout=3.0)
            if self.status in ("training", "paused"):
                self.status = "stopped"
        return self.get_status()

    def evaluate(
        self,
        task: Optional[GymTaskId] = None,
        checkpoint_path: Optional[str] = None,
        n_episodes: int = 3,
        max_steps: int = 100,
    ) -> Dict[str, Any]:
        eval_task = task or self.task
        ckpt = checkpoint_path or self.checkpoint_path or os.path.join(CHECKPOINTS_DIR, f"sb3_ppo_{eval_task}.zip")
        if not os.path.exists(ckpt):
            return {"ok": False, "error": f"Checkpoint not found: {ckpt}"}

        env = AuraHumanoidsGymEnv(AuraRlConfig(task=eval_task, max_steps=max_steps))
        model = PPO.load(ckpt, env=env, device="cpu")
        rewards: List[float] = []
        ee_errors: List[float] = []
        successes = 0
        falls = 0

        for ep in range(n_episodes):
            obs, _ = env.reset(seed=1000 + ep)
            tot_r = 0.0
            last_err = 0.0
            won = False
            fell = False
            for _ in range(max_steps):
                action, _ = model.predict(obs, deterministic=True)
                obs, r, term, trunc, info = env.step(action)
                tot_r += float(r)
                last_err = float(info.get("ee_error_m", 0.0))
                if info.get("is_success"):
                    won = True
                if info.get("fall"):
                    fell = True
                if term or trunc:
                    break
            rewards.append(tot_r)
            ee_errors.append(last_err)
            if won:
                successes += 1
            if fell:
                falls += 1

        self.eval_mean_reward = round(float(np.mean(rewards)), 3)
        self.eval_success_rate = round(successes / max(1, n_episodes), 3)
        self.eval_mean_ee_error_m = round(float(np.mean(ee_errors)), 4)
        return {
            "ok": True,
            "task": eval_task,
            "checkpoint": ckpt,
            "episodes": n_episodes,
            "evalMeanReward": self.eval_mean_reward,
            "evalSuccessRate": self.eval_success_rate,
            "evalFallCount": falls,
            "evalMeanEeErrorM": self.eval_mean_ee_error_m,
        }

    def deploy(self, task: Optional[GymTaskId] = None, checkpoint_path: Optional[str] = None) -> Dict[str, Any]:
        eval_task = task or self.task
        ckpt = checkpoint_path or self.checkpoint_path or os.path.join(CHECKPOINTS_DIR, f"sb3_ppo_{eval_task}.zip")
        if not os.path.exists(ckpt):
            return {"ok": False, "error": f"Checkpoint not found: {ckpt}"}
        self.deployed_model = PPO.load(ckpt, device="cpu")
        self.deployed_task = eval_task
        return {"ok": True, "task": eval_task, "checkpoint": ckpt}

    def get_status(self) -> Dict[str, Any]:
        proc = psutil.Process(os.getpid())
        return {
            "status": self.status,
            "task": self.task,
            "episodeCount": self.episode_count,
            "timesteps": self.timesteps,
            "targetTimesteps": self.target_timesteps,
            "meanReward": self.mean_reward,
            "meanEpLen": self.mean_ep_len,
            "fallCount": self.fall_count,
            "evalSuccessRate": self.eval_success_rate,
            "evalMeanReward": self.eval_mean_reward,
            "evalMeanEeErrorM": self.eval_mean_ee_error_m,
            "checkpointPath": self.checkpoint_path,
            "deployedTask": self.deployed_task,
            "error": self.error_message,
            "cpuPercent": round(psutil.cpu_percent(interval=None), 1),
            "ramMb": round(proc.memory_info().rss / (1024 * 1024), 1),
            "rewardHistory": self.reward_history,
        }
