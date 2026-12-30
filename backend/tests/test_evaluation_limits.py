import json
from importlib import import_module

import pytest

from backend.training import sb3_trainer


@pytest.fixture
def manager(tmp_path):
    manager = sb3_trainer.SB3TrainingManager()
    archive = tmp_path / "policy.zip"
    model = sb3_trainer.PPO(
        "MlpPolicy",
        sb3_trainer.AuraHumanoidsGymEnv(),
        policy_kwargs={"net_arch": [8]},
        device="cpu",
        n_steps=2,
        batch_size=2,
    )
    model.save(archive)
    manager.checkpoint_path = str(archive)
    manager.eval_mean_reward = 12.0
    manager.eval_mean_ee_error_m = 0.4
    manager.eval_success_rate = 0.5
    return manager


@pytest.mark.parametrize("episodes, steps", [(0, 1), (-1, 1), (1, 0), (1, -1)])
def test_empty_evaluation_preserves_last_metrics(manager, episodes, steps):
    result = manager.evaluate(
        checkpoint_path=manager.checkpoint_path, n_episodes=episodes, max_steps=steps
    )
    status = manager.get_status()
    json.dumps(status, allow_nan=False)
    assert result["ok"] is False
    assert status["evalMeanReward"] == 12.0
    assert status["evalMeanEeErrorM"] == 0.4
    assert status["evalSuccessRate"] == 0.5


def test_single_step_evaluation_is_valid(manager):
    result = manager.evaluate(
        checkpoint_path=manager.checkpoint_path, n_episodes=1, max_steps=1
    )
    assert result["ok"] is True
    assert result["episodes"] == 1
    json.dumps(result, allow_nan=False)


def test_api_rejects_empty_evaluations():
    pytest.importorskip("osqp")
    pytest.importorskip("cv2")
    pytest.importorskip("httpx")
    client = import_module("fastapi.testclient").TestClient(
        import_module("backend.api.server").app
    )
    with client:
        for field in ("n_episodes", "max_steps"):
            response = client.post("/api/rl/evaluate", json={field: 0})
            assert response.status_code == 422
            assert response.json()["detail"][0]["loc"] == ["body", field]
