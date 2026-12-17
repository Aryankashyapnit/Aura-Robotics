import math

from backend.api.server import get_rl_interface, get_state, health, reset_sim
from backend.simulation.mujoco_runner import AuraSimulationRunner, JOINT_LIMITS, JOINT_IDS
from backend.training.gym_env_stub import (
    AuraHumanoidsGymEnv,
    AuraRlConfig,
    load_policy_checkpoint,
    train_ppo_clipped_episodes,
)
from backend.training.sb3_trainer import SB3TrainingManager


def test_mujoco_ground_contact_and_standing_balance():
    runner = AuraSimulationRunner()
    runner.reset()
    for _ in range(1800):  # Full 30.0 simulated seconds
        runner.step(1.0 / 60.0)
    payload = runner.get_state_payload(physics_hz=60)
    assert payload["engine"] == "mujoco"
    assert payload["jointCount"] == 35
    assert payload["footContacts"]["left"] is True
    assert payload["footContacts"]["right"] is True
    assert payload["footForcesN"]["left"] > 200.0
    assert payload["footForcesN"]["right"] > 200.0
    assert abs(payload["rootPosition"][2]) < 0.05
    assert payload["fallDetected"] is False


def test_mujoco_joint_limits_clamped():
    runner = AuraSimulationRunner()
    runner.reset()
    runner.set_targets({"j_r_elbow_pitch": 5.0, "j_l_knee_pitch": -5.0})
    assert math.isclose(runner.targets["j_r_elbow_pitch"], JOINT_LIMITS["j_r_elbow_pitch"][1], rel_tol=1e-5)
    assert math.isclose(runner.targets["j_l_knee_pitch"], JOINT_LIMITS["j_l_knee_pitch"][0], rel_tol=1e-5)


def test_fastapi_backend_sync_endpoints():
    h = health()
    assert h["status"] == "ok"
    assert h["joint_count"] == len(JOINT_IDS)

    rst = reset_sim()
    assert "rootPosition" in rst
    assert "rootQuaternion" in rst
    assert get_state()["jointCount"] == len(JOINT_IDS)
    assert get_rl_interface()["status"] == "gymnasium_env_active"


def test_gymnasium_tasks_and_ppo_training(tmp_path):
    for task in ("standing_balance", "controlled_stepping", "arm_reaching", "object_grasping"):
        env = AuraHumanoidsGymEnv(AuraRlConfig(task=task, max_steps=20))
        obs, _ = env.reset(seed=7)
        assert obs.shape == (len(JOINT_IDS) * 2 + 9,)
        obs2, reward, term, trunc, info = env.step([0.0] * len(JOINT_IDS))
        assert obs2.shape == obs.shape
        assert math.isfinite(reward)
        assert isinstance(term, bool) and isinstance(trunc, bool)
        assert "ee_error_m" in info

    ckpt_file = tmp_path / "test_ckpt.json"
    curve = train_ppo_clipped_episodes(
        "standing_balance", epochs=3, rollouts_per_epoch=3, steps_per_ep=10, checkpoint_path=str(ckpt_file)
    )
    assert len(curve) == 3
    assert all(math.isfinite(row["mean_reward"]) for row in curve)
    loaded = load_policy_checkpoint(str(ckpt_file))
    assert loaded["task"] == "standing_balance"
    assert loaded["epochs"] == 3
    assert len(loaded["theta"]) == len(JOINT_IDS)


def test_sb3_ppo_train_evaluate_and_deploy():
    import time
    mgr = SB3TrainingManager()
    mgr.start(task="standing_balance", total_timesteps=256, batch_size=32, max_steps=64)
    while mgr.status == "training":
        time.sleep(0.05)
    assert mgr.status == "completed"
    assert mgr.timesteps >= 256
    assert mgr.checkpoint_path is not None
    ev = mgr.evaluate(task="standing_balance", n_episodes=2, max_steps=64)
    assert ev["ok"] is True
    dep = mgr.deploy(task="standing_balance")
    assert dep["ok"] is True


def test_opencv_perception_manipulation_and_urdf(tmp_path):
    import numpy as np
    from backend.vision.cv_detector import OpenCvPerceptionPipeline
    from backend.simulation.mujoco_manipulation_eval import evaluate_mujoco_arm_reaching_baseline
    from scripts.export_urdf import export_urdf

    cv = OpenCvPerceptionPipeline()
    img = np.zeros((300, 480, 3), dtype=np.uint8)
    img[110:170, 210:270] = (35, 35, 225)
    det = cv.detect_from_bgr(img)
    assert det["source"] == "opencv_image_inference"
    assert len(det["detections"]) >= 1
    assert det["detections"][0]["label"] == "Red Cube"
    assert det["detections"][0]["estimatedDepthMeters"] > 0

    reach = evaluate_mujoco_arm_reaching_baseline(n_trials=3)
    assert reach["trials"] == 3
    assert math.isfinite(reach["mean_ee_error_m"])

    urdf_path = export_urdf(str(tmp_path / "aura_test.urdf"))
    with open(urdf_path, "r", encoding="utf-8") as f:
        xml = f.read()
    assert 'name="j_r_shoulder_pitch"' in xml
    assert 'name="j_l_ankle_pitch"' in xml


def test_mk07_gait_dls_ik_and_curriculum_env():
    import mujoco
    import numpy as np
    from backend.controllers.mujoco_gait_controller import DeterministicMuJoCoGaitController
    from backend.controllers.mujoco_ik import solve_mujoco_dls_ik, check_target_reachability_mj
    from backend.simulation.mujoco_runner import NEUTRAL_POSE
    from backend.training.curriculum_trainer import AuraResidualLocomotionEnv

    runner = AuraSimulationRunner()
    gait = DeterministicMuJoCoGaitController()
    t = gait.compute_targets(runner, 1.0 / 60.0, 0.25)
    assert len(t) == len(JOINT_IDS)

    ee_site = mujoco.mj_name2id(runner.model, mujoco.mjtObj.mjOBJ_SITE, "r_hand_ee")
    target = np.array([-0.24, -0.32, 1.06], dtype=np.float64)
    ok, _ = check_target_reachability_mj(target)
    assert ok is True
    q_sol, err = solve_mujoco_dls_ik(runner.model, runner.data, ee_site, target, NEUTRAL_POSE)
    assert err < 0.02
    assert len(q_sol) == len(JOINT_IDS)

    env = AuraResidualLocomotionEnv(stage=4, max_steps=20, use_gait_prior=True)
    obs, _ = env.reset(seed=11)
    assert obs.shape == (53,)
    obs2, rew, term, trunc, info = env.step(np.zeros(14, dtype=np.float32))
    assert obs2.shape == (53,)
    assert math.isfinite(rew)
    assert "displacement_m" in info


def test_mk08_dynamic_balance_and_whole_body_ik():
    import mujoco
    import numpy as np
    from backend.controllers.dynamic_balance import compute_dynamic_balance_metrics
    from backend.controllers.whole_body_ik import solve_whole_body_ik
    from backend.simulation.mujoco_runner import NEUTRAL_POSE

    runner = AuraSimulationRunner()
    for _ in range(60):
        runner.step(1.0 / 60.0)
    bal = compute_dynamic_balance_metrics(runner.model, runner.data)
    assert bool(bal["staticStable"]) is True
    assert bool(bal["dynamicStable"]) is True
    assert bal["footForcesN"]["left"] > 200.0
    assert bal["footForcesN"]["right"] > 200.0

    ee_site = mujoco.mj_name2id(runner.model, mujoco.mjtObj.mjOBJ_SITE, "r_hand_ee")
    target = np.array([-0.24, -0.32, 1.06], dtype=np.float64)
    q_goal, err = solve_whole_body_ik(runner.model, runner.data, ee_site, target, NEUTRAL_POSE)
    assert err < 0.02
    assert len(q_goal) == len(JOINT_IDS)
