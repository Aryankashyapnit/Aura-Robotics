"""
Optional FastAPI + WebSocket 35-DOF simulation server for AURA MK-02.
Frontend operates completely standalone without running this server.

Run:
  uvicorn backend.api.server:app --host 0.0.0.0 --port 8765
"""

import asyncio
import json
import time
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from backend.simulation.mujoco_runner import AuraSimulationRunner, HAS_MUJOCO, JOINT_IDS
from backend.training.gym_env_stub import AuraHumanoidsGymEnv

app = FastAPI(title="AURA Robotics MK-02 Simulation Bridge", version="0.2.0")
app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_methods=["*"],
    allow_headers=["*"],
)

runner = AuraSimulationRunner()
rl_interface = AuraHumanoidsGymEnv()


@app.get("/health")
def health():
    return {
        "status": "ok",
        "robot": "AURA MK-02",
        "engine": runner.engine,
        "mujoco_available": HAS_MUJOCO,
        "joint_count": len(JOINT_IDS),
    }


@app.post("/api/sim/reset")
def reset_sim():
    return runner.reset()


@app.get("/api/sim/state")
def get_state():
    return runner.get_state_payload(physics_hz=60)


@app.get("/api/rl/interface")
def get_rl_interface():
    return rl_interface.describe()


@app.websocket("/ws/sim")
async def websocket_sim(websocket: WebSocket):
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
                    runner.set_targets(msg["angles"])
                elif mtype == "set_balance" and isinstance(msg.get("enabled"), bool):
                    runner.balance_enabled = msg["enabled"]
                elif mtype == "reset":
                    runner.reset()
                elif mtype == "step":
                    step_dt = float(msg.get("dt", target_dt))
                    runner.step(step_dt)
            except asyncio.TimeoutError:
                pass

            runner.step(target_dt)
            now = time.perf_counter()
            dt_wall = max(1e-4, now - last_tick)
            measured_hz = min(120, max(1, round(1.0 / dt_wall)))
            last_tick = now

            await websocket.send_text(json.dumps(runner.get_state_payload(physics_hz=measured_hz)))

            spent = time.perf_counter() - loop_start
            sleep_for = max(0.001, target_dt - spent)
            await asyncio.sleep(sleep_for)
    except WebSocketDisconnect:
        pass
