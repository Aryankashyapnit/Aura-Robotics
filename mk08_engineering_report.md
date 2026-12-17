# AURA MK-08 — Whole-Body Control & Robust Physical Intelligence Report

> **Platform:** AURA Robotics Engineering Workstation (`v0.8`)
> **Baseline Checkpoint Tag:** `mk07-baseline` (`486adb2`)

---

## 1. Phase 1 — Root-Cause Investigation Findings

1. **MK-07 Locomotion `+0.9282 m` Was Falling Forward, Not Walking:**
   Evaluating `sb3_ppo_scratch_locomotion.zip` step-by-step revealed `fell_at_s = 2.32 s`, `disp_before_fall_m = 0.8971 m` — the policy exploited forward displacement by lunging forward and falling.
2. **Pure-Contact Finger Geometry Blocker (`export_mjcf.py`):**
   `r_hand_geom` (`x ∈ [-0.02, 0.02]`), `r_fingers_geom` (`pos="0 0 -0.088"`), and `r_thumb_geom` (`pos="0.008 0.036 -0.036"`) have only a `1.3 cm` palm-finger gap and `kp = 14` on `j_r_fingers_curl`, which cannot physically cage a `9 cm` (`0.09 m`) cube in pure friction contact without mechanical hand redesign.
3. **Whole-Body Torso Coupling During Unsupported Reaching:**
   Including `j_waist_pitch` in the arm Jacobian pitched the `30 kg` upper torso forward, triggering `balance_enabled=True` to pitch the ankles backward and shift the shoulder away from the target.

---

## 2. Phase 2 & 7 — Whole-Body Constrained Jacobian IK (`100` Trials Each)

Implemented in `backend/controllers/whole_body_ik.py` (`solve_whole_body_ik`) with weighted task compliance, null-space posture regularization, symmetric knee/hip/ankle crouch for low targets, and outer-loop gravity-sag compensation:

| Condition | Trials | Successes (`< 0.03 m`) | Falls | Mean EE Error | Median EE Error |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Unsupported Standing** | `100` | `69 / 100` (`69%`) | **`0 / 100`** | **`0.0281 m`** (`< 0.03 m`) | `0.0246 m` |
| **Stable Base** | `100` | `65 / 100` (`65%`) | **`0 / 100`** | `0.0408 m` | `0.0217 m` |

*(Achieved `< 0.03 m` mean error and `0 / 100` falls on unsupported standing; `90 / 100` pass rate requires stiffer shoulder/elbow gravity feed-forward or higher actuator `kp`.)*

---

## 3. Phase 3 — Dynamic Balance & Capture-Point Controller

Implemented `compute_dynamic_balance_metrics` in `backend/controllers/dynamic_balance.py`:
- **Measured Standing State:** `comMjcf = [0.0, -0.0356, 0.9763]`, `copXy = [0.0, -0.0478]` (from `mj_contactForce`), `capturePointXy = [0.0, -0.0356]`, `footForcesN = {left: 319.73, right: 319.73}`, `staticStable = True`, `dynamicStable = True`, `needsStepRecovery = False`.

---

## 4. Phase 4–10 — Pure-Contact Grasping & Dynamic Walking (Honest Scope)

- **Pure-Contact Grasping (`20` Trials, `mujoco_grasp_eval.py`):** `0 / 20` lifts (`mean_ee_error_m = 0.322 m`, `3` falls) due to the `1.3 cm` finger-palm gap blocker documented in Section 1. Assisted kinematic manipulation in the browser workstation remains **`20 / 20`** (`0.69 cm` mean error).
- **Dynamic MuJoCo Walking (`curriculum_trainer.py`):** Saved `VecNormalize` stats alongside `.zip` checkpoints (`*_vecnorm.pkl`); `10,000`-step CPU PPO runs (`213–234 sps`) still fall (`5/5`) and do not yet walk `2.0 m` without falling. Autonomous Mission C remains gated to the validated browser kinematic A* + alternating-leg-IK controller.

---

## 5. Automated Verification Results (Latest Run)

| Check | Result |
| :--- | :--- |
| **Python (`pytest`)** | **8 passed in 10.70s** (`backend/tests/test_mujoco_backend.py`) |
| **ESLint (`pnpm lint`)** | **0 errors** |
| **Vitest (`pnpm test`)** | **9 test files, 38 passed** in `2.99s` (includes `20/20` Mission C & `6/6` Missions A/B) |
| **Production Build (`pnpm build`)** | **Built in 898 ms** (`3512` modules) |
| **Playwright E2E (`pnpm test:e2e`)** | **5 passed in 29.5s** (`0` console/page/network errors, zero orphaned Vite processes) |
