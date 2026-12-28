from unittest.mock import Mock

import pytest

from backend.training import sb3_trainer


@pytest.fixture
def manager_and_threads(monkeypatch):
    manager = sb3_trainer.SB3TrainingManager()
    # Do not start a PPO run. Control worker liveness without sleeps or real threads.
    threads = Mock()
    monkeypatch.setattr(sb3_trainer, "threading", threads)
    worker = threads.Thread.return_value
    worker.is_alive.return_value = True
    manager.start(task="arm_reaching")
    return manager, threads


def test_start_while_paused_preserves_worker_and_episode_state(manager_and_threads):
    manager, threads = manager_and_threads
    manager.timesteps = 91
    manager.pause()
    status = manager.start(task="standing_balance")
    assert threads.Thread.call_count == 1
    assert status["status"] == "paused"
    assert status["task"] == "arm_reaching"
    assert status["timesteps"] == 91
    assert manager.paused
    assert manager.resume()["status"] == "training"


def test_start_cannot_clear_stop_while_worker_is_exiting(manager_and_threads):
    manager, threads = manager_and_threads
    manager.stop()
    manager.start(task="target_tracking")
    assert threads.Thread.call_count == 1
    assert manager.stop_requested
    assert manager.task == "arm_reaching"

    threads.Thread.return_value.is_alive.return_value = False
    status = manager.start(task="target_tracking")
    assert threads.Thread.call_count == 2
    assert not manager.stop_requested
    assert status["task"] == "target_tracking"
