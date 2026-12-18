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


def test_mk09_hand_open_clearance_and_pure_contact_lift() -> None:
    from backend.simulation.isolated_hand_rig import measure_hand_open_clearance, run_isolated_hand_grasp_benchmark

    clearance = measure_hand_open_clearance()
    assert clearance >= 0.11, f"Expected >= 0.11m open clearance, got {clearance}"
    res = run_isolated_hand_grasp_benchmark(5)
    assert res["mode"] == "isolated_pure_contact_no_weld_no_teleport"
    assert res["lift_and_hold_3s_successes"] >= 4
    assert res["release_successes"] >= 4


def test_mk09_mjcf_urdf_stl_digital_twin_consistency() -> None:
    import os
    import struct
    import xml.etree.ElementTree as ET
    import mujoco

    mjcf_path = os.path.join("backend", "simulation", "aura_mk02.xml")
    urdf_path = os.path.join("backend", "simulation", "aura_mk02.urdf")
    stl_path = os.path.join("public", "models", "aura-hand-assembly.stl")
    assert os.path.exists(mjcf_path)
    assert os.path.exists(urdf_path)
    assert os.path.exists(stl_path)

    urdf_root = ET.parse(urdf_path).getroot()
    rev_joints = [j.attrib["name"] for j in urdf_root.findall("joint") if j.attrib.get("type") == "revolute"]
    assert len(rev_joints) == len(JOINT_IDS)
    assert set(rev_joints) == set(JOINT_IDS)

    with open(stl_path, "rb") as f:
        header = f.read(80)
        tri_count = struct.unpack("<I", f.read(4))[0]
    assert b"AURA MK-09" in header
    assert tri_count == 144

    model = mujoco.MjModel.from_xml_path(mjcf_path)
    pelvis_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "link_pelvis")
    robot_mass = float(model.body_subtreemass[pelvis_id])
    assert 55.0 <= robot_mass <= 75.0


def test_mk09_stable_standing_after_hand_redesign() -> None:
    runner = AuraSimulationRunner()
    runner.reset()
    runner.balance_enabled = True
    for _ in range(180):  # 3.0s standing
        runner.step(1.0 / 60.0)
    st = runner.get_state_payload(60)
    assert not st["fallDetected"]


def test_mk09_lower_body_stepping_audit_executes() -> None:
    from backend.simulation.lower_body_step_rig import run_lower_body_stepping_audit

    res = run_lower_body_stepping_audit()
    assert res["mode"] == "pure_physics_lower_body_no_root_lock"
    assert res["weight_transfer_ok"] is True


def test_mk10_state_estimator_and_lipm_prediction() -> None:
    import numpy as np
    from backend.controllers.lipm import LinearInvertedPendulum
    from backend.controllers.state_estimator import ContactAwareStateEstimator

    runner = AuraSimulationRunner()
    runner.reset()
    for _ in range(20):
        runner.step(1.0 / 60.0)

    est = ContactAwareStateEstimator()
    s = est.estimate(runner.model, runner.data, 1.0 / 60.0)
    assert s["supportMode"] == "double"
    assert s["groundReactionForcesN"]["total"] > 400.0
    assert "capturePointXy" in s and "stabilityMarginM" in s

    lipm = LinearInvertedPendulum(com_height_m=0.93)
    pred = lipm.predict_trajectory(
        np.array([0.0, 0.0]),
        np.array([0.0, 0.0]),
        np.zeros((10, 2)),
        0.04,
    )
    assert pred.shape == (10, 2)
    val = lipm.validate_against_mujoco(pred, pred, np.full(10, 0.93))
    assert val["within_lipm_assumptions"] is True
    assert val["rmse_m"] == 0.0


def test_mk10_mpc_feasibility_fallback_and_endpoint() -> None:
    import numpy as np
    from backend.api.server import get_mpc_state
    from backend.controllers.mpc_controller import LipmMpcController

    mpc = LipmMpcController(horizon=10, dt=0.04)
    N = mpc.horizon
    out = mpc.solve(
        np.array([0.0, 0.0]),
        np.array([0.0, 0.0]),
        np.zeros((N, 2)),
        np.zeros((N, 2)),
        np.zeros((N, 2)),
        [(-0.14, 0.14, -0.10, 0.08)] * N,
    )
    assert "solved" in out["solverStatus"]
    assert out["usedFallback"] is False
    assert out["realtimeFeasible"] is True
    assert len(out["predictedComTrajectoryXy"]) == N

    # Force fallback via non-finite input
    fb = mpc.solve(
        np.array([float("nan"), 0.0]),
        np.array([0.0, 0.0]),
        np.zeros((N, 2)),
        np.zeros((N, 2)),
        np.zeros((N, 2)),
        [(-0.10, 0.10, -0.10, 0.10)] * N,
    )
    assert fb["usedFallback"] is True

    body = get_mpc_state()
    assert body["available"] is True
    assert "mpc" in body and "stateEstimate" in body


def test_mk10_single_leg_support_and_footstep_emergency_stop() -> None:
    from backend.controllers.footstep_planner import ClosedLoopFootstepPlanner
    from backend.controllers.state_estimator import ContactAwareStateEstimator

    runner = AuraSimulationRunner()
    runner.reset()
    runner.step(1.0 / 60.0)
    est = ContactAwareStateEstimator()
    s = est.estimate(runner.model, runner.data, 1.0 / 60.0)
    planner = ClosedLoopFootstepPlanner()
    planner.emergency_stop()
    plan = planner.update_and_plan(s, 1.0 / 60.0, cmd_vel_mps=0.25)
    assert plan["supportLeg"] is None
    assert plan["swingLiftM"] == 0.0


def test_mk11_contact_fsm_hysteresis_and_swing_continuity() -> None:
    from backend.controllers.locomotion_fsm import ContactAwareLocomotionFSM
    from backend.controllers.swing_trajectory import compute_swing_foot_target, quintic_blend

    fsm = ContactAwareLocomotionFSM(debounce_ticks=3, contact_on_n=18.0, contact_off_n=8.0)
    mock_est = {
        "groundReactionForcesN": {"left": 500.0, "right": 2.0},
        "groundTruth": {"comPosMjcf": [0.0, -0.01, 0.93]},
        "footLocationsMjcf": {"left": [0.105, -0.028, 0.037], "right": [-0.105, -0.028, 0.037]},
    }
    # Hysteresis requires 3 consecutive ticks < 8N before right contact clears
    for tick in range(2):
        res = fsm.step(mock_est, 0.05, want_step=True)
        assert res["debouncedContacts"]["right"] is True
    res3 = fsm.step(mock_est, 0.05, want_step=True)
    assert res3["debouncedContacts"]["right"] is False
    assert fsm.state == "WEIGHT_TRANSFER"

    s0, ds0 = quintic_blend(0.0)
    s1, ds1 = quintic_blend(1.0)
    assert s0 == 0.0 and ds0 == 0.0
    assert s1 == 1.0 and ds1 == 0.0
    fwd, lift = compute_swing_foot_target(0.5, 0.04, 0.04, "SWING")
    assert 0.019 < fwd < 0.021 and lift > 0.035


def test_mk11_coordinator_arbitration_id_wbc_and_controlled_step() -> None:
    from backend.controllers.coordinator import ControllerCoordinator
    from backend.controllers.inverse_dynamics_wbc import InverseDynamicsWBC
    from backend.controllers.state_estimator import ContactAwareStateEstimator
    from backend.simulation.mpc_walking_eval import run_controlled_step_trial

    runner = AuraSimulationRunner()
    runner.reset()
    runner.step(1.0 / 60.0)
    est = ContactAwareStateEstimator()
    s = est.estimate(runner.model, runner.data, 1.0 / 60.0)
    wbc = InverseDynamicsWBC()
    tgt = wbc.compute_targets(runner, s, (0.0, -0.011), (0.0, -0.011), None)
    assert wbc.last_tau_ff_norm >= 0.0

    coord = ControllerCoordinator()
    arb = coord.apply_arbitrated_command(runner, wbc_targets=tgt)
    assert runner.balance_enabled is False
    assert arb["saturationCount"] == 0

    coord.trigger_emergency_stop(runner)
    estop_arb = coord.apply_arbitrated_command(runner, wbc_targets=tgt)
    assert estop_arb["owner"] == "EMERGENCY_STOP"

    step_res = run_controlled_step_trial(0.04, 0.042)
    assert step_res["success"] is True
    assert step_res["fell"] is False
    assert step_res["returned_double"] is True
    assert step_res["swing_foot_forward_m"] >= 0.015


def test_mk12_complete_sls_and_load_transfer_stability() -> None:
    from backend.simulation.single_leg_support_eval import run_single_leg_support_trials

    res = run_single_leg_support_trials(2)
    assert res["falls"] == 0
    assert res["sls_3s_ok"] == 2
    assert res["return_double_ok"] == 2
    assert res["complete_ok"] == 2
    assert res["mean_max_clearance_m"] >= 0.02


def test_mk12_diagnostics_and_skill_precondition_gating() -> None:
    from backend.api.server import get_mpc_state, get_skills_status

    mpc_st = get_mpc_state()
    assert mpc_st["available"] is True
    assert "diagnostics" in mpc_st
    assert "supportLegLoadPct" in mpc_st["diagnostics"]

    sk = get_skills_status()
    assert sk["skills"]["single_leg_support_and_return"]["status"] == "physically_validated"
    assert sk["skills"]["continuous_walking"]["status"] == "unavailable"
    assert sk["missions"]["mission_b_walk_1m"]["enabled"] is False
    assert sk["missions"]["assisted_browser_demo"]["enabled"] is True


def test_mk12_full_body_grasp_verification_metrics() -> None:
    from backend.simulation.mujoco_grasp_eval import evaluate_physical_grasp_trials

    res = evaluate_physical_grasp_trials(1)
    assert res["mode"] == "mk12_payload_aware_full_body_pure_contact"
    assert "stable_grasp_verified" in res
    assert "mean_lift_height_m" in res
    assert "mean_hold_slip_m" in res


def test_mk12_1_alternating_two_step_stability() -> None:
    from backend.simulation.mpc_walking_eval import run_controlled_step_trial

    res = run_controlled_step_trial(0.04, 0.042, n_target_steps=2, max_sim_s=10.0, seed=12201)
    assert res["success"] is True
    assert res["fell"] is False
    assert res["steps_completed"] == 2
    assert res["alternating_legs"] == ["left", "right"]
    assert res["pelvis_forward_m"] > 0.01
    assert res["returned_double"] is True
