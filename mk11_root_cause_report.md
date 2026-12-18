# AURA MK-11 — Root-Cause Failure Audit Report

**Baseline Tag:** `mk10-baseline` (`3cd5a57`)
**Trace Files:** `docs/benchmarks/mk11_failure_traces.json`, `docs/benchmarks/mk11_failure_traces.csv`

## 1. Critical Discovery: False-Positive MK-10 Single-Leg Support (`20/20` Artifact)
Recording the full physics trajectory in `scripts/record_mk11_failure_traces.py` exposed a critical bug in MK-10's `fallDetected` check (`pelvis_z < 0.48 m` only):
- During `sls_return_double_support`, by `t = 2.02 s` (`SINGLE_SUPPORT`), the robot had already pitched forward (`pitch = 0.997 rad`, `com_y = -0.425 m`) and **landed chest-first onto the `0.74 m`-high `workbench_table`** (`pos="0 -0.56 0.37"`).
- Because the workbench held `pelvis_z` at `0.85–0.91 m`, `pelvis_z < 0.48 m` never triggered, causing MK-10 to report `0` falls and `20/20` 3-second single-leg support while `foot_forces` were `0.0 N` (`return_double_ok: 0/20`)!

## 2. Exact Root Causes of Stability Loss (`t = 0.22 s .. 0.92 s`)
Inspecting `mk11_failure_traces.csv` rows 21–30 (`controlled_1_step`):
1. **Uncompensated Forward COM Drift (`com_y`: `-0.011 m` → `-0.158 m` by `t = 0.92 s`):**
   - `solve_sagittal_leg_ik(0, 0, crouch_m=0.020)` bends the knees (`+0.44 rad`) and ankles (`-0.22 rad`), which shifts the torso/pelvis forward relative to the foot sole center unless `hip_pitch` / `ankle_pitch` bias is calibrated to keep `subtree_com[1]` over `-0.028 m`.
   - Meanwhile, `footstep_planner.py` commanded `st_y = st_foot[1] + 0.017` (`-0.011 m`) and `wbc_controller.py` lacked sagittal COM integral/derivative feedback on the stance ankle pitch (`j_l/r_ankle_pitch`), letting `com_y` run away forward past the `-0.138 m` toe edge of the foot support polygon.
2. **Lateral Weight-Transfer Sign/Gain Mismatch (`com_x`: `0.0` → `-0.0326 m`):**
   - When shifting weight onto `left` (`+0.105 m`), `j_l_hip_roll` (`axis="0 -1 0"`) and `j_l_ankle_roll` (`axis="0 -1 0"`) had conflicting signs between `wbc_controller.py` and `AuraSimulationRunner.balance_target_xy`, pushing `com_x` toward `-X` (right) instead of `+X` (left).
3. **Full-Body Manipulation Falls (`16/20` in MK-10):**
   - Driven by the same sagittal balance instability + workbench collision when reaching forward toward `y = -0.35 m` without compliant arm impedance or COM rearward compensation.

## 3. MK-11 Remediation Plan (Strict Execution Priority)
1. **Fix `fallDetected`** in `mujoco_runner.py` to include pelvis tilt (`|pitch| > 0.50 rad` or `|roll| > 0.50 rad`) and verify locmotion/SLS in clear floor space (`workbench_table` moved away during locomotion benchmarks).
2. **Build Contact-Aware Locomotion FSM** (`backend/controllers/locomotion_fsm.py`) with all 12 required states, contact hysteresis, and debounce.
3. **Implement Controller Arbitration & Smooth Quintic Swing Trajectory** (`backend/controllers/coordinator.py`, `backend/controllers/swing_trajectory.py`).
4. **Solve Return-to-Double-Support (`>= 18/20`)** first, then **1 Controlled Forward Step (`0.03–0.05 m`)**, then **Unsupported Arm & Full-Body Manipulation**, and only proceed further if prerequisites pass.
