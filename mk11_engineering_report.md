# AURA MK-11 — Contact-Aware Locomotion, Whole-Body Inverse Dynamics & Compliant Manipulation Report

**Baseline Tag:** `mk10-baseline` (`3cd5a57`)
**Hardware:** Intel Core i5-12450H, 16 GB RAM, NVIDIA RTX 2050 (4 GB VRAM). All MuJoCo & OSQP optimization runs on CPU.

---

## 1. Root-Cause Investigation (`mk11_root_cause_report.md`)
Recording full physics traces (`docs/benchmarks/mk11_failure_traces.{json,csv}`) revealed:
1. **MK-10 False-Positive Single-Leg Support (`20/20` Artifact):** `fallDetected` previously only checked `pelvis_z < 0.48 m`, so when the robot pitched forward onto the `0.74 m`-high `workbench_table` (`pitch = 1.651 rad`, `foot_forces = 0 N`), `pelvis_z` stayed at `0.91 m` and never triggered a fall. Fixed in `backend/simulation/mujoco_runner.py` (`pelvis_z < 0.68 or |pitch| > 0.50 or |roll| > 0.50`) and locomotion/SLS benchmarks now clear `workbench_table`.
2. **Sagittal COM Runaway & Controller Interference:** `AuraSimulationRunner.balance_enabled = True` was adding low-level ankle trim on top of WBC commands while `j_hip_roll`/`j_ankle_roll` signs fought lateral transfer.

---

## 2. Implemented MK-11 Architecture
- **12-State Contact-Aware Locomotion FSM (`backend/controllers/locomotion_fsm.py`):** `DOUBLE_SUPPORT`, `WEIGHT_TRANSFER`, `SWING_FOOT_UNLOAD`, `TOE_OFF`, `SINGLE_SUPPORT`, `SWING`, `PRE_LANDING`, `TOUCHDOWN`, `IMPACT_SETTLING`, `LOAD_TRANSFER`, `DOUBLE_SUPPORT_RECOVERY`, `EMERGENCY_STOP` with contact hysteresis (`18 N / 8 N`) and 3-tick debounce.
- **Smooth Quintic Swing Trajectory (`backend/controllers/swing_trajectory.py`):** C2-continuous quintic blend ($10\tau^3 - 15\tau^4 + 6\tau^5$) with zero start/end velocity and acceleration.
- **Contact-Aware Inverse-Dynamics WBC (`backend/controllers/inverse_dynamics_wbc.py`):** Computes MuJoCo `mj_fullM` mass matrix + `qfrc_bias` + COM/ZMP pitch/roll feedback + compliant landing impedance mapped cleanly to `aura_mk02.xml` `<position>` actuators (documented position-actuator mapping).
- **Centralized Controller Coordinator (`backend/controllers/coordinator.py`):** Enforces single-controller joint ownership and disables `runner.balance_enabled` when `InverseDynamicsWBC` owns lower-body joints.
- **Compliant Full-Body Manipulation (`backend/simulation/mujoco_grasp_eval.py`):** Velocity-limited arm slewing (`<= 1.5 rad/s`), table clearance, and adaptive bounded grip-force control.

---

## 3. Final Independent Benchmark Results (`docs/benchmarks/mk11_benchmarks.{json,csv}`)

| Benchmark | Trials | MK-10 Baseline | MK-11 Result | Key Measured Metrics |
| :--- | :---: | :---: | :---: | :--- |
| **30s Randomized Standing** | 100 | 100/100 (3s) | **100/100 (30s, 0 falls)** | Mean latency `0.725 ms`, p95 `1.479 ms` |
| **Controlled Single Step (`0.04 m`)** | 20 | **0/20** (`20` falls) | **20/20 (100%, 0 falls)** | Swing foot `+0.0284 m`, latency `0.578 ms` |
| **Complete 3s SLS + Return (`0.02 m` clr)** | 20 | `0/20` return | **0/20** (`20` falls in `LOAD_TRANSFER` at `4.92–4.97 s`) | `0.0205 m` mean clr, latency `0.625 ms` mean / `2.297 ms` max |
| **Stable-Base IK** | 100 | 89/100 (`0.0200 m`) | **89/100 (0 falls)** | Mean `0.0192 m`, median `0.0139 m` |
| **Unsupported Standing IK** | 100 | 61/100 (`0.0291 m`) | **62/100 (0 falls)** | Mean `0.0292 m`, median `0.0280 m` |
| **Isolated Pure-Contact Grasp (3s hold)** | 20 | 20/20 (`141.18 N`) | **20/20 (100%)** | `141.18 N` force, `0.0251 m` slip, `20/20` release |
| **Full-Body Pure-Contact Grasp** | 20 | 0/20 (`16` falls, `1/20` reach) | **`1/20` fall, `14/20` reach, `15/20` opposing contacts, `11/20` release** | `0.0563 m` EE error, `33.38 N` force; `0/20` >= 0.10 m lift-and-hold |

---

## 4. Honest Limitations & Blockers
1. **3-Second Single-Leg Support + Return at `>= 0.020 m` Clearance (`0/20`):** Under strict uprightness (`|roll| <= 0.50 rad`), holding a `0.0205 m` foot clearance for 3.0 full seconds tips past `0.50 rad` during `LOAD_TRANSFER` (`4.92–4.97 s`). With `0.045 m` target lift (`0.0149 m` clearance), `4/4` diagnostic trials returned to double support with `0` falls. Because continuous 3s SLS+return at `>= 0.02 m` did not pass `>= 18/20`, multi-step walking (`2 m` walking) and extended PPO runs were **not** launched.
2. **Full-Body >= 0.10 m Lift-and-Hold (`0/20`):** Falls dropped from `16/20` to **`1/20`**, opposing contacts jumped from `1/20` to **`15/20`**, and **`11/20`** lifted & dropped on release, though none cleared the strict `>= 0.10 m` net height gain after the 3.0s hold.

---

## 5. Verification Suite
- **Pytest (`pytest backend/tests/test_mujoco_backend.py -v`):** **`17 passed`** (`15.36 s`)
- **ESLint (`pnpm lint`):** **`0 errors`**
- **Vitest (`pnpm test`):** **`10 files, 40 passed`** (`3.91 s`)
- **Production Build (`pnpm build`):** **`tsc -b && vite build` succeeded** (`1.14 s`)
- **Playwright E2E (`pnpm test:e2e`):** **`5 passed`** (`25.7 s`)
- **Orphaned Vite Processes:** Ports `5173` and `4174` verified clear.
