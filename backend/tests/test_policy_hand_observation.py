import asyncio
from importlib import import_module
from unittest.mock import AsyncMock, Mock

import mujoco
import numpy as np
import pytest
from fastapi import WebSocketDisconnect

from backend.training.gym_env_stub import AuraHumanoidsGymEnv, AuraRlConfig

# The API also imports the optional MPC and vision backends.
pytest.importorskip("osqp")
pytest.importorskip("cv2")
server = import_module("backend.api.server")


@pytest.mark.parametrize("elbow", [-0.2, -1.2])
def test_deployed_reaching_policy_observes_same_hand_as_training(monkeypatch, elbow):
    env = AuraHumanoidsGymEnv(AuraRlConfig(task="arm_reaching"))
    env.reset()
    runner = env.runner
    runner.data.joint("j_r_elbow_pitch").qpos[0] = elbow
    mujoco.mj_forward(runner.model, runner.data)
    expected = env._get_obs()
    x, y, z = runner.data.site("r_hand_ee").xpos
    np.testing.assert_allclose(expected[-6:-3], [x, z, -y])

    policy = Mock()
    policy.predict.return_value = (np.zeros(len(server.JOINT_IDS)), None)
    monkeypatch.setattr(server, "runner", runner)
    monkeypatch.setattr(server, "operating_mode", "policy_execution")
    monkeypatch.setattr(server.sb3_manager, "deployed_model", policy)
    socket = AsyncMock()
    socket.receive_text.return_value = "{}"
    socket.send_text.side_effect = WebSocketDisconnect()
    asyncio.run(server.websocket_sim(socket))

    policy.predict.assert_called_once()
    actual = policy.predict.call_args.args[0]
    assert actual.dtype == np.float32
    np.testing.assert_array_equal(actual, expected)


def test_training_and_deployment_share_kinematic_fallback(monkeypatch):
    env = AuraHumanoidsGymEnv()
    monkeypatch.setattr(env.runner, "model", None)
    monkeypatch.setattr(env.runner, "data", None)
    assert (
        server.right_hand_position(env.runner)
        == env._get_r_hand_three()
        == (-0.29, 0.78, 0.16)
    )
