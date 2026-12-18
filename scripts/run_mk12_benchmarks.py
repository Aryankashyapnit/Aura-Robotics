"""
MK-12 Section 19: Final Independent Benchmark Suite.
Saves raw JSON & CSV to docs/benchmarks/mk12_benchmarks.{json,csv}.
"""

from __future__ import annotations

import csv
import json
import os
import time
from typing import Any, Dict

import numpy as np

from backend.controllers.whole_body_ik import evaluate_whole_body_ik_100
from backend.simulation.isolated_hand_rig import run_isolated_hand_grasp_benchmark
from backend.simulation.mpc_walking_eval import run_controlled_step_trial
from backend.simulation.mujoco_grasp_eval import evaluate_physical_grasp_trials
from backend.simulation.single_leg_support_eval import run_single_leg_support_trials
from scripts.run_mk11_benchmarks import run_standing_30s_100


def main() -> None:
    t0 = time.perf_counter()
    results: Dict[str, Any] = {}

    print("1/7 Running 100 randomized 30-second standing trials...")
    results["standing_30s_100"] = run_standing_30s_100(100)

    print("2/7 Running 20 complete 3s SLS + 2s return-to-double-support trials...")
    results["sls_and_return_20"] = run_single_leg_support_trials(20)

    print("3/7 Running 20 controlled single-step (0.04m) trials...")
    s1 = [run_controlled_step_trial(0.04, 0.042, n_target_steps=1, max_sim_s=6.0) for _ in range(20)]
    results["controlled_single_step_20"] = {
        "trials": 20,
        "successes": sum(1 for r in s1 if r["success"]),
        "falls": sum(1 for r in s1 if r["fell"]),
        "mean_pelvis_fwd_m": round(float(np.mean([r["pelvis_forward_m"] for r in s1])), 4),
        "mean_swing_foot_fwd_m": round(float(np.mean([r["swing_foot_forward_m"] for r in s1])), 4),
        "ctrl_latency_mean_ms": round(float(np.mean([r["ctrl_latency_mean_ms"] for r in s1])), 3),
        "ctrl_latency_p95_ms": round(float(np.mean([r["ctrl_latency_p95_ms"] for r in s1])), 3),
    }

    print("4/7 Running 20 alternating-step (2-step) trials...")
    s2 = [run_controlled_step_trial(0.04, 0.042, n_target_steps=2, max_sim_s=9.0) for _ in range(20)]
    results["alternating_2_step_20"] = {
        "trials": 20,
        "successes": sum(1 for r in s2 if r["success"]),
        "falls": sum(1 for r in s2 if r["fell"]),
        "mean_pelvis_fwd_m": round(float(np.mean([r["pelvis_forward_m"] for r in s2])), 4),
        "mean_l_foot_fwd_m": round(float(np.mean([r["l_foot_forward_m"] for r in s2])), 4),
        "mean_r_foot_fwd_m": round(float(np.mean([r["r_foot_forward_m"] for r in s2])), 4),
        "note": "2-meter walking skipped per Section 19 because alternating stepping prerequisite failed.",
    }

    print("5/7 Running 100 stable-base & 100 unsupported IK trials...")
    results["ik_stable_base_100"] = evaluate_whole_body_ik_100(100, False)
    results["ik_unsupported_100"] = evaluate_whole_body_ik_100(100, True)

    print("6/7 Running 20 isolated pure-contact grasping trials...")
    results["isolated_grasp_20"] = run_isolated_hand_grasp_benchmark(20)

    print("7/7 Running 20 full-body pure-contact grasping trials...")
    results["full_body_grasp_20"] = evaluate_physical_grasp_trials(20)

    results["total_benchmark_wall_s"] = round(time.perf_counter() - t0, 2)

    os.makedirs("docs/benchmarks", exist_ok=True)
    with open("docs/benchmarks/mk12_benchmarks.json", "w", encoding="utf-8") as fj:
        json.dump(results, fj, indent=2)
    with open("docs/benchmarks/mk12_benchmarks.csv", "w", newline="", encoding="utf-8") as fc:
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
