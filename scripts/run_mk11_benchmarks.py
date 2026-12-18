"""
MK-11 Section 19: Final Independent Benchmark Suite.
Saves raw JSON & CSV to docs/benchmarks/mk11_benchmarks.{json,csv}.
"""

from __future__ import annotations

import csv
import json
import os
import time
from typing import Any, Dict, List

import numpy as np

from backend.controllers.coordinator import ControllerCoordinator
from backend.controllers.inverse_dynamics_wbc import InverseDynamicsWBC
from backend.controllers.mpc_controller import LipmMpcController
from backend.controllers.state_estimator import ContactAwareStateEstimator
from backend.controllers.whole_body_ik import evaluate_whole_body_ik_100
from backend.simulation.isolated_hand_rig import run_isolated_hand_grasp_benchmark
from backend.simulation.mpc_walking_eval import run_controlled_step_trial
from backend.simulation.mujoco_grasp_eval import evaluate_physical_grasp_trials
from backend.simulation.mujoco_runner import AuraSimulationRunner, NEUTRAL_POSE
from backend.simulation.single_leg_support_eval import run_single_leg_support_trials


def run_standing_30s_100(n_trials: int = 100) -> Dict[str, Any]:
    runner = AuraSimulationRunner()
    est = ContactAwareStateEstimator()
    mpc = LipmMpcController(horizon=14, dt=0.04)
    wbc = InverseDynamicsWBC()
    coord = ControllerCoordinator()
    rng = np.random.default_rng(1119)
    N = mpc.horizon
    dt = 1.0 / 60.0

    successes = 0
    falls = 0
    ctrl_ms: List[float] = []
    for _ in range(n_trials):
        runner.reset()
        est.reset()
        coord.reset()
        for jn in ("j_waist_pitch", "j_waist_roll", "j_l_shoulder_pitch", "j_r_shoulder_pitch"):
            runner.targets[jn] = float(NEUTRAL_POSE[jn] + rng.uniform(-0.05, 0.05))
        fell = False
        # 30 simulated seconds = 1800 steps at 60 Hz; run MPC/WBC every 3 ticks (20 Hz) for CPU efficiency
        for step_idx in range(1800):
            if step_idx % 3 == 0:
                t0 = time.perf_counter()
                s = est.estimate(runner.model, runner.data, dt * 3)
                com = np.array(s["groundTruth"]["comPosMjcf"][:2])
                vel = np.array(s["groundTruth"]["comVelMjcf"][:2])
                com_ref = np.tile([0.0, -0.011], (N, 1))
                out = mpc.solve(com, vel, com_ref, np.zeros((N, 2)), com_ref, [(-0.14, 0.14, -0.11, 0.06)] * N)
                wbc_tgt = wbc.compute_targets(runner, s, (0.0, -0.011), tuple(out["zmpCommandXy"]), None, crouch_m=0.0)
                coord.apply_arbitrated_command(runner, wbc_targets=wbc_tgt)
                ctrl_ms.append((time.perf_counter() - t0) * 1000.0)
            runner.step(dt)
            if step_idx % 30 == 0 and runner.get_state_payload(60)["fallDetected"]:
                fell = True
                break
        if fell or runner.get_state_payload(60)["fallDetected"]:
            falls += 1
        else:
            successes += 1

    return {
        "benchmark": "standing_30s_randomized_100",
        "trials": n_trials,
        "successes": successes,
        "falls": falls,
        "success_rate": round(successes / n_trials, 3),
        "ctrl_latency_mean_ms": round(float(np.mean(ctrl_ms)), 3),
        "ctrl_latency_p95_ms": round(float(np.percentile(ctrl_ms, 95)), 3),
    }


def main() -> None:
    t0 = time.perf_counter()
    results: Dict[str, Any] = {}

    print("1/7 Running 100 randomized 30-second standing trials...")
    results["standing_30s_100"] = run_standing_30s_100(100)

    print("2/7 Running 20 complete single-leg support & return trials...")
    results["sls_and_return_20"] = run_single_leg_support_trials(20)

    print("3/7 Running 20 controlled single-step (0.04m) trials...")
    step_trials = [run_controlled_step_trial(0.04, 0.042) for _ in range(20)]
    results["controlled_single_step_20"] = {
        "trials": 20,
        "successes": sum(1 for r in step_trials if r["success"]),
        "falls": sum(1 for r in step_trials if r["fell"]),
        "mean_pelvis_fwd_m": round(float(np.mean([r["pelvis_forward_m"] for r in step_trials])), 4),
        "mean_swing_foot_fwd_m": round(float(np.mean([r["swing_foot_forward_m"] for r in step_trials])), 4),
        "ctrl_latency_mean_ms": round(float(np.mean([r["ctrl_latency_mean_ms"] for r in step_trials])), 3),
    }

    print("4/7 Running 100 stable-base & 100 unsupported IK trials...")
    results["ik_stable_base_100"] = evaluate_whole_body_ik_100(100, False)
    results["ik_unsupported_100"] = evaluate_whole_body_ik_100(100, True)

    print("5/7 Running 20 isolated pure-contact grasping trials...")
    results["isolated_grasp_20"] = run_isolated_hand_grasp_benchmark(20)

    print("6/7 Running 20 full-body pure-contact grasping trials...")
    results["full_body_grasp_20"] = evaluate_physical_grasp_trials(20)

    results["total_benchmark_wall_s"] = round(time.perf_counter() - t0, 2)

    os.makedirs("docs/benchmarks", exist_ok=True)
    with open("docs/benchmarks/mk11_benchmarks.json", "w", encoding="utf-8") as fj:
        json.dump(results, fj, indent=2)
    with open("docs/benchmarks/mk11_benchmarks.csv", "w", newline="", encoding="utf-8") as fc:
        w = csv.writer(fc)
        w.writerow(["benchmark", "trials", "successes", "falls", "success_rate", "key_metric"])
        for k, v in results.items():
            if not isinstance(v, dict):
                continue
            tr = v.get("trials", 0)
            su = v.get("successes", v.get("complete_ok", v.get("lift_and_hold_3s_successes", 0)))
            fa = v.get("falls", 0)
            sr = v.get("success_rate", round(su / max(1, tr), 3))
            km = v.get("mean_ee_error_m", v.get("mean_swing_foot_fwd_m", v.get("mean_opposing_contact_n", v.get("ctrl_latency_mean_ms", ""))))
            w.writerow([k, tr, su, fa, sr, km])

    print(json.dumps(results, indent=2))


if __name__ == "__main__":
    main()
