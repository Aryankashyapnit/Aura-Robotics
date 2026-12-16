"""
Optional FastAPI + WebSocket simulation server for AURA Robotics.
Frontend operates completely standalone without running this server.

Run:
  uvicorn backend.api.server:app --host 0.0.0.0 --port 8765
"""

import asyncio
import json
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from backend.simulation.mujoco_runner import AuraSimulationRunner, HAS_MUJOCO
from backend.training.gym_env_stub import AuraReachEnvInterface

app = FastAPI(title="AURA Robotics Optional Simulation Bridge", version="0.1.0")
app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_methods=["*"],
    allow_headers=["*"],
)

runner = AuraSimulationRunner()
rl_interface = AuraRlConfigInterface = AuraReachEnvInterface()


@app.get("/health")
def health():
    return {
        "status": "ok",
        "robot": "AURA MK-01",
        "engine": runner.engine,
        "mujoco_available": HAS_MUJOCO,
    }


@app.get("/api/rl/interface")
def get_rl_interface():
    return rl_interface.describe()


@app.websocket("/ws/sim")
async def websocket_sim(websocket: WebSocket):
    await websocket.accept()
    try:
        while True:
            # Non-blocking check for incoming control targets
            try:
                raw = await asyncio.wait_for(websocket.receive_text(), timeout=0.016)
                msg = json.loads(raw)
                if msg.get("type") == "set_targets" and isinstance(msg.get("angles"), dict):
                    runner.set_targets(msg["angles"])
            except asyncio.TimeoutError:
                pass

            angles = runner.step(1.0 / 60.0)
            await websocket.send_text(
                json.dumps(
                    {
                        "type": "joint_state",
                        "simTime": runner.sim_time,
                        "physicsHz": 60,
                        "engine": runner.engine,
                        "angles": angles,
                    }
                )
            )
            await asyncio.sleep(1.0 / 60.0)
    except WebSocketDisconnect:
        pass
