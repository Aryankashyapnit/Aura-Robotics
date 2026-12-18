# AURA MK-10 — Model Predictive Control & Dynamic Whole-Body Intelligence Report

**Baseline Tag:** `mk09-baseline` (`d0e52ca`)
**Hardware:** Intel Core i5-12450H, 16 GB RAM, NVIDIA RTX 2050 (4 GB VRAM). All MuJoCo & OSQP MPC optimization runs on CPU.

---

## 1. Root-Cause Audit Summary
Before modifying controllers, we audited the MK-09 codebase (`mk10_root_cause_report.md` artifact) and identified:
1. **`AuraSimulationRunner.balance_enabled = True` Conflict:** Low-level ankle trim previously referenced the midpoint between both feet (`0.5 * (l + r)`), fighting intentional lateral weight transfer during single-leg support and stepping. Fixed by adding `balance_target_xy` so `AuraSimulationRunner` tracks the MPC/WBC ZMP target.
2. **Coordinate Axis Swap in Initial WBC Prototype:** In MuJoCo's Z-up (`-Y` forward) frame, rotation around X is **pitch** and rotation around Y is **roll**. Fixing the axis mapping resolved waist feedback instability during single-leg support.
3. **Excessive Isolated Grip Force (`167.83 N`):** Monotonic finger closure without an upper force band caused high contact spikes.

---

## 2. Implemented MK-10 Modules
- **Contact-Aware State Estimator (`backend/controllers/state_estimator.py`):** Computes ground-truth & sensor-filtered COM position/velocity, torso orientation (quat + RPY), angular velocity, 35-DOF joint states, foot contact locations, 6D contact wrenches, COP, support polygon, Capture Point, stability margin, and actuator effort/saturation.
- **Linear Inverted Pendulum Model (`backend/controllers/lipm.py`):** Exact ZOH discrete LIPM (`c_ddot = (g / z_c) * (c - p_zmp)`), Capture Point calculation, multi-step trajectory rollout, and MuJoCo validation with explicit constant-height assumption checks (`|z - z_c| <= 0.08 m`).
- **OSQP Model Predictive Control (`backend/controllers/mpc_controller.py`):** Warm-started receding-horizon QP (`horizon = 14`, `dt = 0.04 s`) with time-varying support polygon ZMP constraints, time limits (`10 ms`), feasibility checks, and Capture-Point PD fallback. Measured CPU solve latency: **`0.185 – 0.217 ms`** (well within `40 ms` MPC period and `16.67 ms` 60 Hz step).
- **Contact-Constrained Whole-Body Controller (`backend/controllers/wbc_controller.py`):** Documented task-priority position-control + sagittal leg IK + MPC ZMP/COM tracking approximation (not full torque inverse dynamics).
- **Closed-Loop Footstep Planner (`backend/controllers/footstep_planner.py`):** Alternating stance planning, capture-point stride adjustment, turning, and emergency stop.
- **Engineering Visualization & Backend API (`backend/api/server.py`, `src/components/viewport/StabilityOverlay.tsx`):** Added `/api/sim/mpc-state` exposing live state estimation + MPC trajectory/latency, and added live LIPM **Capture Point** ring (`#38BDF8`) to the 3D stability overlay.

---

## 3. Complete MK-10 Benchmark Results (`docs/benchmarks/mk10_benchmarks.json`, `.csv`)

| Benchmark | Trials | Successes | Falls | MK-09 Baseline | MK-10 Result | Key Metric |
| :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| **Randomized Standing (3.0 s)** | 100 | **100** | **0** | 100/100 (MK-06) | **100/100 (100%)** | `0.217 ms` MPC solve, `28.88` effort |
| **7-Stage Single-Leg Support (3.0 s)** | 20 | **20** | **0** | `0/1` (fell) | **20/20 (100%)** | `0.185 ms` MPC solve, `0` falls (`return_double_ok: 0/20` within window) |
| **Controlled Stepping (1-step)** | 20 | **0** | **20** | Failed | **0/20 (FAIL)** | `0.29 m` mean disp; failed upright pitch check (`2m` walking skipped) |
| **Stable-Base IK** | 100 | **89** | **0** | 89/100 (`0.0200 m`) | **89/100 (89%)** | `mean = 0.0200 m`, `median = 0.0161 m` |
| **Unsupported Standing IK** | 100 | **61** | **0** | 61/100 (`0.0291 m`) | **61/100 (61%)** | `mean = 0.0291 m`, `median = 0.0275 m` |
| **Isolated Pure-Contact Grasp (3s hold)** | 20 | **20** | — | 20/20 (`167.83 N`) | **20/20 (100%)** | **`141.18 N`** (`-15.9%` force), `0.0251 m` slip, `20/20` release |
| **Full-Body Pure-Contact Grasp** | 20 | **0** | **16** | 1/20 (`12` falls) | **0/20 (FAIL)** | `1/20` reach/opposing contact, `0.795 m` mean EE error |

---

## 4. Honest Limitations & Blockers
1. **Dynamic Multi-Step Walking (`0/20`):** While lateral weight transfer and 3.0-second Single-Leg Support now pass **20/20 with 0 falls** via MPC + WBC, forward stepping pitches forward past the upright threshold (`0.459 rad`) during swing-foot impact. Per Section 16, 2-meter walking was skipped because the 1-step prerequisite failed, and no extended PPO RL run was launched.
2. **Full-Body Unsupported Grasping (`0/20`):** Isolated pure-contact grasping passes **20/20** with reduced grip force (`141.18 N`), but full-body standing grasping over the raised workbench still induces table/arm contact disturbances (`16/20` falls).
3. **Return-to-Double-Support Contact Settlement:** In `single_leg_support_20`, all 20 trials maintained 3.0s single-leg balance with 0 falls, but `return_double_ok` scored `0/20` under the strict simultaneous dual-foot contact threshold within the return window.

---

## 5. Reproducibility & Verification Commands
- Benchmarks: `$env:PYTHONPATH='.'; .\.venv\Scripts\python.exe scripts/run_mk10_benchmarks.py`
- Backend Tests: `$env:PYTHONPATH='.'; .\.venv\Scripts\python.exe -m pytest backend/tests/test_mujoco_backend.py -v`
- Frontend Checks: `pnpm lint`, `pnpm test`, `pnpm build`, `pnpm test:e2e`
