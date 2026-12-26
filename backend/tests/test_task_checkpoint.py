import pytest

from backend.training import sb3_trainer


@pytest.fixture
def manager(tmp_path, monkeypatch):
    monkeypatch.setattr(sb3_trainer, "CHECKPOINTS_DIR", str(tmp_path))
    manager = sb3_trainer.SB3TrainingManager()
    previous = tmp_path / "sb3_ppo_standing_balance.zip"
    model = sb3_trainer.PPO(
        "MlpPolicy",
        sb3_trainer.AuraHumanoidsGymEnv(),
        n_steps=2,
        batch_size=2,
        policy_kwargs={"net_arch": [8]},
        device="cpu",
    )
    model.save(previous)
    manager.checkpoint_path = str(previous)
    return manager


@pytest.mark.parametrize("operation", ["evaluate", "deploy"])
def test_missing_task_never_loads_last_policy(manager, operation):
    kwargs = {"n_episodes": 1, "max_steps": 1} if operation == "evaluate" else {}
    result = getattr(manager, operation)(task="arm_reaching", **kwargs)
    assert result["ok"] is False
    assert "sb3_ppo_arm_reaching.zip" in result["error"]
    assert manager.deployed_model is None


def test_task_default_and_explicit_override(manager, tmp_path):
    target = tmp_path / "sb3_ppo_arm_reaching.zip"
    model = sb3_trainer.PPO.load(manager.checkpoint_path, device="cpu")
    model.save(target)
    result = manager.evaluate(task="arm_reaching", n_episodes=1, max_steps=1)
    assert result["checkpoint"] == str(target)
    assert manager.deploy(task="arm_reaching")["checkpoint"] == str(target)
    custom = manager.checkpoint_path
    assert (
        manager.deploy(task="arm_reaching", checkpoint_path=custom)["checkpoint"]
        == custom
    )
    assert manager.deploy()["checkpoint"] == custom
