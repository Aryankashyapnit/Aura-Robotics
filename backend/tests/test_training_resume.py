from unittest.mock import Mock

import pytest

from backend.training import sb3_trainer


@pytest.mark.parametrize("name", ["missing.zip", "summary.json", "directory.zip"])
def test_invalid_resume_cannot_overwrite_saved_policy(tmp_path, monkeypatch, name):
    monkeypatch.setattr(sb3_trainer, "CHECKPOINTS_DIR", str(tmp_path))
    source = tmp_path / name
    if name.endswith(".json"):
        source.write_text("{}")
    if name.startswith("directory"):
        source.mkdir()
    saved = tmp_path / "sb3_ppo_standing_balance.zip"
    saved.write_bytes(b"existing policy")
    ppo = Mock()
    monkeypatch.setattr(sb3_trainer, "PPO", ppo)
    manager = sb3_trainer.SB3TrainingManager()
    manager.start(resume_checkpoint=str(source))
    manager._thread.join(timeout=5)
    assert manager.status == "error"
    assert name in manager.error_message
    ppo.assert_not_called()
    ppo.load.assert_not_called()
    assert saved.read_bytes() == b"existing policy"
    assert not (tmp_path / "sb3_ppo_standing_balance_meta.json").exists()


@pytest.mark.parametrize("resume", [True, False])
def test_training_selects_requested_initialization(tmp_path, monkeypatch, resume):
    monkeypatch.setattr(sb3_trainer, "CHECKPOINTS_DIR", str(tmp_path))
    source = tmp_path / "previous.zip"
    source.touch()
    ppo = Mock()
    monkeypatch.setattr(sb3_trainer, "PPO", ppo)
    manager = sb3_trainer.SB3TrainingManager()
    manager.start(resume_checkpoint=str(source) if resume else None)
    manager._thread.join(timeout=5)
    assert manager.status == "completed"
    if resume:
        ppo.assert_not_called()
        ppo.load.assert_called_once()
        assert ppo.load.call_args.args == (str(source),)
        ppo.load.return_value.learn.assert_called_once()
    else:
        ppo.load.assert_not_called()
        ppo.assert_called_once()
        ppo.return_value.learn.assert_called_once()
