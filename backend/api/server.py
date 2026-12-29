"""
FastAPI + WebSocket 35-DOF MuJoCo simulation & SB3 PPO training server for AURA MK-05.
Frontend operates standalone in browser fallback mode when this server is offline.

Run:
  uvicorn backend.api.server:app --host 0.0.0.0 --port 8765
"""

import asyncio
import json
import time
from typing import Any, Dict, Optional

import numpy as np
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from pydantic import BaseModel

from backend.simulation.mujoco_runner import AuraSimulationRunner, HAS_MUJOCO, JOINT_IDS, JOINT_LIMITS, NEUTRAL_POSE
from backend.controllers.state_estimator import ContactAwareStateEstimator
from backend.controllers.mpc_controller import LipmMpcController
from backend.training.gym_env_stub import AuraHumanoidsGymEnv, GymTaskId
from backend.training.sb3_trainer import SB3TrainingManager
from backend.vision.cv_detector import OpenCvPerceptionPipeline

app = FastAPI(title="AURA Robotics MK-05 Physical AI Server", version="0.5.0")
app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_methods=["*"],
    allow_headers=["*"],
)

runner = AuraSimulationRunner()
state_estimator = ContactAwareStateEstimator()
mpc_controller = LipmMpcController()
rl_interface = AuraHumanoidsGymEnv()
sb3_manager = SB3TrainingManager()
cv_pipeline = OpenCvPerceptionPipeline()
operating_mode: str = "dynamic"  # "kinematic" | "dynamic" | "policy_execution"


class TrainStartRequest(BaseModel):
    task: GymTaskId = "standing_balance"
    total_timesteps: int = 1024
    learning_rate: float = 3e-4
    batch_size: int = 64
    seed: int = 42
    max_steps: int = 128
    resume_checkpoint: Optional[str] = None


class EvalRequest(BaseModel):
    task: Optional[GymTaskId] = None
    checkpoint_path: Optional[str] = None
    n_episodes: int = 3
    max_steps: int = 100


class DeployRequest(BaseModel):
    task: Optional[GymTaskId] = None
    checkpoint_path: Optional[str] = None


class ModeRequest(BaseModel):
    mode: str


class VisionDetectRequest(BaseModel):
    image_base64: str
    fov_deg: float = 72.0


@app.get("/health")
def health() -> Dict[str, Any]:
    return {
        "status": "ok",
        "robot": "AURA MK-05",
        "engine": runner.engine,
        "mujoco_available": HAS_MUJOCO,
        "joint_count": len(JOINT_IDS),
        "operating_mode": operating_mode,
        "deployed_policy_task": sb3_manager.deployed_task,
    }


@app.post("/api/sim/reset")
def reset_sim() -> Dict[str, Any]:
    return runner.reset()


@app.post("/api/sim/mode")
def set_mode(req: ModeRequest) -> Dict[str, Any]:
    global operating_mode
    if req.mode in ("kinematic", "dynamic", "policy_execution"):
        operating_mode = req.mode
    return {"operating_mode": operating_mode, "deployed_task": sb3_manager.deployed_task}


@app.get("/api/sim/state")
def get_state() -> Dict[str, Any]:
    payload = runner.get_state_payload(physics_hz=60)
    payload["operatingMode"] = operating_mode
    return payload


@app.get("/api/sim/mpc-state")
def get_mpc_state() -> Dict[str, Any]:
    if runner.model is None or runner.data is None:
        return {"available": False, "reason": "MuJoCo not active"}
    est = state_estimator.estimate(runner.model, runner.data, 1.0 / 60.0)
    com = np.array(est["groundTruth"]["comPosMjcf"][:2])
    vel = np.array(est["groundTruth"]["comVelMjcf"][:2])
    poly = est["supportPolygon"]
    N = mpc_controller.horizon
    bounds = [(poly["minX"], poly["maxX"], poly["minY"], poly["maxY"])] * N
    com_ref = np.tile([0.0, -0.011], (N, 1))
    mpc_out = mpc_controller.solve(com, vel, com_ref, np.zeros((N, 2)), com_ref, bounds)
    grf = est["groundReactionForcesN"]
    total_grf = max(1.0, float(grf["total"]))
    return {
        "available": True,
        "stateEstimate": est,
        "mpc": mpc_out,
        "diagnostics": {
            "supportLegLoadPct": {
                "left": round(100.0 * float(grf["left"]) / total_grf, 1),
                "right": round(100.0 * float(grf["right"]) / total_grf, 1),
            },
            "stabilityMarginM": est["stabilityMarginM"],
            "actuatorSaturationCount": est["actuatorSaturationCount"],
        },
    }


@app.get("/api/sim/skills-status")
def get_skills_status() -> Dict[str, Any]:
    """MK-12 Section 14 & 15: Honest physical skill verification & mission precondition gating."""
    return {
        "skills": {
            "standing_balance_30s": {"status": "physically_validated", "benchmark": "100/100 (0 falls)"},
            "single_leg_support_and_return": {"status": "physically_validated", "benchmark": "20/20 (3s SLS + 2s return, 0 falls)"},
            "controlled_single_step": {"status": "physically_validated", "benchmark": "20/20 (0.04m step, 0 falls)"},
            "alternating_stepping": {"status": "experimental", "benchmark": "0/20 (failed DOUBLE_SUPPORT_RECOVERY at 5.45s)"},
            "continuous_walking": {"status": "unavailable", "benchmark": "Gated pending alternating_stepping >= 90%"},
            "isolated_grasping": {"status": "physically_validated", "benchmark": "20/20 (0.1575m clearance)"},
            "full_body_manipulation": {"status": "partially_validated", "benchmark": "15/20 opposing contacts, <0.10m net lift"},
        },
        "missions": {
            "mission_a_dynamic_pick_place": {"enabled": False, "reason": "Requires full_body_manipulation lift >= 0.10m (16/20)"},
            "mission_b_walk_1m": {"enabled": False, "reason": "Requires continuous_walking >= 90%"},
            "mission_c_warehouse": {"enabled": False, "reason": "Requires Mission A and Mission B"},
            "assisted_browser_demo": {"enabled": True, "reason": "Kinematic/assisted demonstration (not pure-contact physics)"},
        },
    }


@app.get("/api/rl/interface")
def get_rl_interface() -> Dict[str, Any]:
    return rl_interface.describe()


@app.post("/api/rl/train/start")
def rl_train_start(req: TrainStartRequest) -> Dict[str, Any]:
    return sb3_manager.start(
        task=req.task,
        total_timesteps=req.total_timesteps,
        learning_rate=req.learning_rate,
        batch_size=req.batch_size,
        seed=req.seed,
        max_steps=req.max_steps,
        resume_checkpoint=req.resume_checkpoint,
    )


@app.post("/api/rl/train/pause")
def rl_train_pause() -> Dict[str, Any]:
    return sb3_manager.pause()


@app.post("/api/rl/train/resume")
def rl_train_resume() -> Dict[str, Any]:
    return sb3_manager.resume()


@app.post("/api/rl/train/stop")
def rl_train_stop() -> Dict[str, Any]:
    return sb3_manager.stop()


@app.get("/api/rl/train/status")
def rl_train_status() -> Dict[str, Any]:
    return sb3_manager.get_status()


@app.post("/api/rl/evaluate")
def rl_evaluate(req: EvalRequest) -> Dict[str, Any]:
    return sb3_manager.evaluate(
        task=req.task,
        checkpoint_path=req.checkpoint_path,
        n_episodes=req.n_episodes,
        max_steps=req.max_steps,
    )


@app.post("/api/rl/deploy")
def rl_deploy(req: DeployRequest) -> Dict[str, Any]:
    global operating_mode
    res = sb3_manager.deploy(task=req.task, checkpoint_path=req.checkpoint_path)
    if res.get("ok"):
        operating_mode = "policy_execution"
    return {**res, "operating_mode": operating_mode}


@app.get("/api/rl/checkpoints")
def rl_checkpoints() -> Dict[str, Any]:
    return {"checkpoints": sb3_manager.list_checkpoints()}


@app.post("/api/vision/detect")
def vision_detect(req: VisionDetectRequest) -> Dict[str, Any]:
    return cv_pipeline.detect_from_base64(req.image_base64, fov_deg=req.fov_deg)


@app.websocket("/ws/sim")
async def websocket_sim(websocket: WebSocket) -> None:
    global operating_mode
    await websocket.accept()
    target_dt = 1.0 / 60.0
    measured_hz = 60
    last_tick = time.perf_counter()

    try:
        while True:
            loop_start = time.perf_counter()
            try:
                raw = await asyncio.wait_for(websocket.receive_text(), timeout=0.002)
                msg = json.loads(raw)
                mtype = msg.get("type")
                if mtype == "set_targets" and isinstance(msg.get("angles"), dict):
                    if operating_mode != "policy_execution":
                        runner.set_targets(msg["angles"])
                elif mtype == "set_balance" and isinstance(msg.get("enabled"), bool):
                    runner.balance_enabled = msg["enabled"]
                elif mtype == "set_mode" and msg.get("mode") in ("kinematic", "dynamic", "policy_execution"):
                    operating_mode = msg["mode"]
                elif mtype == "reset":
                    runner.reset()
                elif mtype == "step":
                    step_dt = float(msg.get("dt", target_dt))
                    runner.step(step_dt)
            except asyncio.TimeoutError:
                pass

            invalid_action = False
            if operating_mode == "policy_execution" and sb3_manager.deployed_model is not None:
                st = runner.get_state_payload(physics_hz=measured_hz)
                q = [runner.angles[jid] for jid in JOINT_IDS]
                qd = [runner.velocities[jid] for jid in JOINT_IDS]
                com = st.get("comWorld", [0.0, 0.94, 0.01])
                obs = np.array(q + qd + list(com) + [-0.29, 0.78, 0.16, -0.20, 0.85, 0.43], dtype=np.float32)
                action, _ = sb3_manager.deployed_model.predict(obs, deterministic=True)
                # Clamping a NaN can silently turn it into the upper joint limit.
                invalid_action = not np.isfinite(action).all()
                if not invalid_action:
                    targets: Dict[str, float] = {}
                    for idx, jid in enumerate(JOINT_IDS):
                        if idx < len(action):
                            lo, hi = JOINT_LIMITS[jid]
                            mid = 0.5 * (lo + hi)
                            half = 0.5 * (hi - lo)
                            base = NEUTRAL_POSE.get(jid, mid)
                            targets[jid] = max(lo, min(hi, base + float(action[idx]) * half * 0.45))
                    runner.set_targets(targets)

            runner.step(target_dt)
            now = time.perf_counter()
            dt_wall = max(1e-4, now - last_tick)
            measured_hz = min(120, max(1, round(1.0 / dt_wall)))
            last_tick = now

            payload = runner.get_state_payload(physics_hz=measured_hz)
            payload["operatingMode"] = operating_mode
            if invalid_action:
                payload["policyError"] = "Ignored non-finite policy action, keeping previous targets"
            await websocket.send_text(json.dumps(payload))

            spent = time.perf_counter() - loop_start
            sleep_for = max(0.001, target_dt - spent)
            await asyncio.sleep(sleep_for)
    except WebSocketDisconnect:
        pass
