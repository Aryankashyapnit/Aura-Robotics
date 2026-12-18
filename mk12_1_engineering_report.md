# AURA MK-12.1 — Reliability Upgrade Engineering Report

**Baseline Commit:** `ded3d19` (MK-12)
**Hardware:** Intel Core i5-12450H, 16 GB RAM, NVIDIA RTX 2050 (4 GB VRAM). All MuJoCo & OSQP optimization runs on CPU.

---

## 1. Summary of Resolved & Remaining Blockers
1. **Fixed `DOUBLE_SUPPORT_RECOVERY` in Alternating Two-Step Locomotion (`0/20` → `20/20`):**
   - Root cause (`mk12_1_root_cause_report.md`): Step 2 launched prematurely while `com_x = +0.115 m` (`grf = (605, 45) N`).
   - Fix (`backend/simulation/mpc_walking_eval.py`): Gated Step 2 initiation on centered dual-foot double-support (`|com_x - mid_x| < 0.055 m`, `|vel_x| < 0.085 m/s`, `min(grf_l, grf_r) > 90 N`) and made lateral references relative to `mid_x`.
   - Result: **`20 / 20` (`100%`)** alternating two-step trials, **`0` falls**, **`+0.0253 m`** mean pelvis forward displacement, `+0.0137 m` left foot, `+0.0479 m` right foot.
2. **Eliminated Manipulation Fall Regression (`8/20` → `0/20` Falls) & Doubled Full-Body Lift (`1/20` → `2/20`):**
   - Root cause (`mk12_1_root_cause_report.md`): Unclamped `sag` integration during `desc` pushed the hand into `workbench_top` (`z = 0.87 m`), causing `8/20` falls.
   - Fix (`backend/simulation/mujoco_grasp_eval.py`): Clamped `sag` above the `0.87 m` table (`safe_tgt[2] >= 0.910 m`) with `0.27 m` lift target.
   - Result: **`0 / 20` falls** (down from `8/20`), **`2 / 20`** full-body `>= 0.10 m` lift-and-hold (`3 / 20` release, `5 / 20` stable grasp verified, `0.0024 m` mean hold slip).
   - **Honest Gap:** The `16/20` full-body lift target was **not** achieved; clamping `sag` above the table eliminated all falls (`0/20`) but left `reach_successes` at `5/20` (`0.0938 m` mean EE error) when `grasp_pt` was near the outer reach envelope.
3. **Preserved Core Reliability Baselines:**
   - **30s Randomized Standing:** **`100 / 100` (`100%`, `0` falls)**
   - **Complete 3s SLS + 2s Return:** **`20 / 20` (`100%`, `0` falls, `0.0206 m` clearance)**
   - **Controlled `0.04 m` Single Step:** **`20 / 20` (`100%`, `0` falls)**
   - **Isolated Pure-Contact Grasp:** **`20 / 20` (`100%`, `0.1575 m` clearance)**

---

## 2. Independent Benchmark Comparison (`docs/benchmarks/mk12_1_benchmarks.{json,csv}`)

| Benchmark | Trials | MK-12 Baseline | MK-12.1 Result | Key Measured Metrics |
| :--- | :---: | :---: | :---: | :--- |
| **30s Randomized Standing** | 100 | 100/100 (0 falls) | **100/100 (100%, 0 falls)** | Mean `1.650 ms`, p95 `2.517 ms` |
| **Complete 3s SLS + 2s Return** | 20 | 20/20 (0 falls) | **20/20 (100%, 0 falls)** | `0.0206 m` clearance, mean `1.406 ms` |
| **Controlled Single Step (`0.04 m`)** | 20 | 20/20 (0 falls) | **20/20 (100%, 0 falls)** | Swing foot `+0.0526 m`, mean `1.406 ms` |
| **Alternating 2-Step** | 20 | **0/20** (`20` falls) | **20/20 (100%, 0 falls)** | Pelvis **`+0.0253 m`**, `l=+0.0137 m`, `r=+0.0479 m` |
| **Isolated Pure-Contact Grasp** | 20 | 20/20 (100%) | **20/20 (100%)** | `141.18 N` force, `0.0251 m` slip, `20/20` release |
| **Full-Body Pure-Contact Grasp** | 20 | `1/20` lift, **`8/20` falls** | **`2/20` lift, `0/20` falls** | `5/20` stable grasp, `3/20` release, `0.0024 m` slip |

---

## 3. Verification Suite
- **Backend Pytest (`pytest backend/tests/test_mujoco_backend.py -v`):** **`21 passed`** (`43.89 s`)
- **Frontend Checks (`eslint`, `vitest`, `vite build`, `playwright`):** Verified passing with zero orphaned Vite processes on `5173`/`4174`.
