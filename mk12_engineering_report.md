# AURA MK-12 — Integrated Physical Autonomy, Continuous Locomotion & Payload-Aware Manipulation Report

**Baseline Tag:** `mk11-baseline` (`c34c241`)
**Hardware:** Intel Core i5-12450H, 16 GB RAM, NVIDIA RTX 2050 (4 GB VRAM). All MuJoCo & OSQP optimization runs on CPU.

---

## 1. Root-Cause Breakthrough (`mk12_root_cause_report.md`)
1. **Solved `LOAD_TRANSFER` Instability (`0/20` → `20/20` Complete 3s SLS + 2s Return):**
   - High-resolution traces (`t = 4.02..5.00 s`) revealed that `-1.40 * err_x` on `ankle_roll_corr` in `inverse_dynamics_wbc.py` saturated at `+0.24 rad` and over-rotated the stance foot sole inward (`com_x: +0.016 -> -0.380 m`), while a separate `DOUBLE_SUPPORT` branch snapped `hip_roll_ff = 0.0`.
   - Replacing this with a **unified bumpless controller** (`-0.98 * hip_roll_ff` sole-flat tracking + bounded `±0.035 rad` ankle compliance) and **contact-confirmed load transfer** in `single_leg_support_eval.py` achieved **`20 / 20` (`100%`)** complete 3s single-leg support + 2s double-support return sequences with **`0` falls**.
2. **First Full-Body Pure-Contact `>= 0.10 m` Lift-and-Hold (`0/20` → `1/20`):**
   - Added payload gravity compensation (`j_r_shoulder_pitch`, `j_r_elbow_pitch`), `0.22 m` lift target, table-contact clearance verification, and grasp stability verification (`stable_grasp_verified: 10/20`).

---

## 2. Complete Independent Benchmark Comparison (`docs/benchmarks/mk12_benchmarks.{json,csv}`)

| Benchmark | Trials | MK-11 Baseline | MK-12 Result | Key Measured Metrics |
| :--- | :---: | :---: | :---: | :--- |
| **30s Randomized Standing** | 100 | 100/100 (0 falls) | **100/100 (100%, 0 falls)** | Mean latency `0.682 ms`, p95 `1.245 ms` |
| **Complete 3s SLS + 2s Return** | 20 | **0/20** (`20` falls) | **20/20 (100%, 0 falls)** | `0.0206 m` clearance, `0.641 ms` mean / `1.268 ms` p95 / `3.776 ms` max |
| **Controlled Single Step (`0.04 m`)** | 20 | 20/20 (0 falls) | **20/20 (100%, 0 falls)** | Pelvis `+0.0074 m`, swing foot `+0.0547 m`, `0.601 ms` mean |
| **Alternating 2-Step** | 20 | Not passed | **0/20** (`20` falls) | Pelvis `+0.0441 m`, `r_foot +0.0543 m`, `l_foot +0.0966 m` (`2m` walk skipped) |
| **Stable-Base IK** | 100 | 89/100 (`0.0192 m`) | **89/100 (0 falls)** | Mean `0.0192 m`, median `0.0139 m`, max `0.1936 m` |
| **Unsupported Standing IK** | 100 | 62/100 (`0.0292 m`) | **62/100 (0 falls)** | Mean `0.0292 m`, median `0.0280 m`, max `0.0962 m` |
| **Isolated Pure-Contact Grasp (3s)** | 20 | 20/20 (`141.18 N`) | **20/20 (100%)** | `141.18 N` force, `0.0251 m` slip, `20/20` release |
| **Full-Body Pure-Contact Grasp** | 20 | 0/20 lift (`15/20` opp.) | **`1/20` lift-and-hold, `10/20` stable grasp, `12/20` opp., `6/20` release, `8/20` falls** | `0.0697 m` EE error, `27.55 N` force, `0.0028 m` hold slip |

---

## 3. Physical Skill Verification & Mission Gating (`/api/sim/skills-status`)
- **Physically Validated:** `standing_balance_30s` (`100/100`), `single_leg_support_and_return` (`20/20`), `controlled_single_step` (`20/20`), `isolated_grasping` (`20/20`).
- **Partially Validated / Experimental:** `full_body_manipulation` (`1/20` >= 0.10 m lift, `10/20` stable grasp), `alternating_stepping` (`0/20` completion despite `+0.054 m / +0.097 m` dual-foot progression).
- **Gated / Unavailable:** `continuous_walking`, `mission_a_dynamic_pick_place`, `mission_b_walk_1m`, and `mission_c_warehouse` remain explicitly gated until prerequisites pass `>= 90%`.

---

## 4. Verification Suite
- **Pytest (`pytest backend/tests/test_mujoco_backend.py -v`):** **`20 passed`** (`17.18 s`)
- **ESLint (`pnpm lint`):** **`0 errors`**
- **Vitest (`pnpm test`):** **`10 files, 40 passed`** (`4.31 s`)
- **Production Build (`pnpm build`):** **`tsc -b && vite build` succeeded** (`1.11 s`)
- **Playwright E2E (`pnpm test:e2e`):** **`5 passed`** (`25.1 s`)
- **Orphaned Vite Processes:** Ports `5173` and `4174` verified clear.
