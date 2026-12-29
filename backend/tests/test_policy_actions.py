import asyncio
import json
from importlib import import_module
from unittest.mock import AsyncMock, Mock

import numpy as np
import pytest

from backend.training.gym_env_stub import JOINT_IDS, AuraHumanoidsGymEnv


@pytest.mark.parametrize("value", [np.nan, np.inf, -np.inf])
def test_invalid_action_leaves_episode_unchanged(value):
    env = AuraHumanoidsGymEnv()
    env.reset()
    original = env.runner.targets.copy()
    action = np.ones(len(JOINT_IDS))
    action[-1] = value
    with pytest.raises(ValueError, match="finite"):
        env.step(action)
    assert env.step_count == 0
    assert env.runner.sim_time == 0
    assert env.runner.targets == original
    env.step(np.zeros(len(JOINT_IDS)))
    assert env.step_count == 1


def test_invalid_deployed_action_holds_targets_and_reports_error(monkeypatch):
    pytest.importorskip("osqp")
    pytest.importorskip("cv2")
    server = import_module("backend.api.server")
    runner = server.AuraSimulationRunner()
    original = runner.targets.copy()
    action = np.ones(len(JOINT_IDS))
    action[0] = np.nan
    policy = Mock()
    policy.predict.side_effect = [(action, None), (np.ones(len(JOINT_IDS)), None)]
    monkeypatch.setattr(server, "runner", runner)
    monkeypatch.setattr(server, "operating_mode", "policy_execution")
    monkeypatch.setattr(server.sb3_manager, "deployed_model", policy)
    socket = AsyncMock()
    socket.receive_text.return_value = "{}"
    frames = []

    async def capture(payload):
        frames.append((json.loads(payload), runner.targets.copy()))
        if len(frames) == 2:
            raise server.WebSocketDisconnect()

    socket.send_text.side_effect = capture
    asyncio.run(server.websocket_sim(socket))
    assert frames[0][1] == original
    assert "non-finite" in frames[0][0]["policyError"]
    assert frames[1][1] != original
    assert "policyError" not in frames[1][0]
