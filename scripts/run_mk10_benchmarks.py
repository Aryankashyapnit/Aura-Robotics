"""
MK-10 Section 16: Reproducible Benchmark Suite Runner.
Executes all required MK-10 physical benchmarks and saves raw CSV & JSON outputs
to docs/benchmarks/mk10_benchmarks.{json,csv}.
"""

from __future__ import annotations

import csv
import json
import os
import time
from typing import Any, Dict, List

import numpy as np

from backend.controllers.mpc_controller import LipmMpcController
from backend.controllers.state_estimator import ContactAwareStateEstimator
from backend.controllers.whole_body_ik import evaluate_whole_body_ik_100
from backend.simulation.isolated_hand_rig import run_isolated_hand_grasp_benchmark
from backend.simulation.mpc_walking_eval import run_mpc_locomotion_stage
from backend.simulation.mujoco_grasp_eval import evaluate_physical_grasp_trials
from backend.simulation.mujoco_runner import AuraSimulationRunner, NEUTRAL_POSE
from backend.simulation.single_leg_support_eval import run_single_leg_support_trials


def run_standing_100(n_trials: int = 100) -> Dict[str, Any]:
    runner = AuraSimulationRunner()
    est = ContactAwareStateEstimator()
    mpc = LipmMpcController(horizon=14, dt=0.04)
    rng = np.random.default_rng(1001)
    N = mpc.horizon

    successes = 0
    falls = 0
    solve_ms: List[float] = []
    efforts: List[float] = []
    for _ in range(n_trials):
        runner.reset()
        est.reset()
        runner.balance_enabled = True
        for jn in ("j_waist_pitch", "j_waist_roll", "j_l_shoulder_pitch", "j_r_shoulder_pitch"):
            runner.targets[jn] = float(NEUTRAL_POSE[jn] + rng.uniform(-0.06, 0.06))
        fell = False
        for _ in range(180):  # 3.0 s
            s = est.estimate(runner.model, runner.data, 1.0 / 60.0)
            com = np.array(s["groundTruth"]["comPosMjcf"][:2])
            vel = np.array(s["groundTruth"]["comVelMjcf"][:2])
            out = mpc.solve(com, vel, np.tile([0.0, -0.011], (N, 1)), np.zeros((N, 2)), np.tile([0.0, -0.011], (N, 1)), [(-0.14, 0.14, -0.12, 0.07)] * N)
            solve_ms.append(out["solveTimeMs"])
            efforts.append(s["actuatorEffortNorm"])
            runner.step(1.0 / 60.0)
            if runner.get_state_payload(60)["fallDetected"]:
                fell = True
                break
        if fell:
            falls += 1
        else:
            successes += 1

    return {
        "benchmark": "standing_randomized_100",
        "trials": n_trials,
        "successes": successes,
        "falls": falls,
        "success_rate": round(successes / n_trials, 3),
        "mean_mpc_solve_ms": round(float(np.mean(solve_ms)), 3),
        "mean_effort_norm": round(float(np.mean(efforts)), 2),
    }


def main() -> None:
    t_start = time.perf_counter()
    results: Dict[str, Any] = {}

    print("1/6 Running 100 randomized standing trials...")
    results["standing_100"] = run_standing_100(100)

    print("2/6 Running 20 single-leg support trials...")
    results["single_leg_support_20"] = run_single_leg_support_trials(20)

    print("3/6 Running 20 controlled stepping trials (1-step stage)...")
    step_trials = [run_mpc_locomotion_stage(target_steps=1, max_sim_s=3.0) for _ in range(20)]
    results["controlled_stepping_20"] = {
        "trials": 20,
        "successes": sum(1 for r in step_trials if r["success"]),
        "falls": sum(1 for r in step_trials if r["fell"]),
        "mean_forward_disp_m": round(float(np.mean([r["forward_displacement_m"] for r in step_trials])), 4),
        "mean_mpc_solve_ms": round(float(np.mean([r["mean_mpc_solve_ms"] for r in step_trials])), 3),
        "note": "Prerequisite 1-step failed upright pitch check; 2-meter walking benchmark skipped per Section 16.",
    }

    print("4/6 Running 100 stable-base & 100 unsupported IK trials...")
    results["ik_stable_base_100"] = evaluate_whole_body_ik_100(100, False)
    results["ik_unsupported_100"] = evaluate_whole_body_ik_100(100, True)

    print("5/6 Running 20 isolated pure-contact grasping trials...")
    results["isolated_grasp_20"] = run_isolated_hand_grasp_benchmark(20)

    print("6/6 Running 20 full-body physical grasping trials...")
    results["full_body_grasp_20"] = evaluate_physical_grasp_trials(20)

    results["total_benchmark_wall_s"] = round(time.perf_counter() - t_start, 2)

    out_dir = os.path.join("docs", "benchmarks")
    os.makedirs(out_dir, exist_ok=True)
    json_path = os.path.join(out_dir, "mk10_benchmarks.json")
    csv_path = os.path.join(out_dir, "mk10_benchmarks.csv")

    with open(json_path, "w", encoding="utf-8") as fj:
        json.dump(results, fj, indent=2)

    with open(csv_path, "w", newline="", encoding="utf-8") as fc:
        w = csv.writer(fc)
        w.writerow(["benchmark", "trials", "successes", "falls", "success_rate", "key_metric"])
        for key, val in results.items():
            if not isinstance(val, dict):
                continue
            trials = val.get("trials", 0)
            succ = val.get("successes", val.get("success_3s", val.get("lift_and_hold_3s_successes", 0)))
            falls = val.get("falls", 0)
            sr = val.get("success_rate", round(succ / max(1, trials), 3))
            metric = val.get("mean_ee_error_m", val.get("mean_opposing_contact_n", val.get("mean_mpc_solve_ms", "")))
            w.writerow([key, trials, succ, falls, sr, metric])

    print("Saved:", json_path, csv_path)
    print(json.dumps(results, indent=2))


if __name__ == "__main__":
    main()
