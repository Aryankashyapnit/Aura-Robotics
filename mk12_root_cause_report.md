# AURA MK-12 — Root-Cause & Reproducibility Report

**Baseline Tag:** `mk11-baseline` (`c34c241`)

## 1. Reproduced MK-11 Baseline Benchmarks
- **Controlled 0.04 m Single Step (`mpc_walking_eval.py`):** Reproduced `success=True, fell=False`, swing foot forward `+0.0284 m`, dual-foot landing (`0.556–0.578 ms` latency).
- **Complete 3s SLS + Return (`single_leg_support_eval.py`):** Reproduced `0/20` (`falls=20` in `LOAD_TRANSFER` at `4.92–4.97 s` exceeding `0.50 rad` roll).
- **Full-Body Pure-Contact Grasp (`mujoco_grasp_eval.py`, 5-trial check):** Reproduced `falls=0/5`, `reach=4/5` (`0.0477 m`), `opposing_contacts=4/5`, `release=2/5`, `lift_and_hold_3s_successes=0/5` (`mean_opposing_contact_n=31.67 N`).

## 2. Why Controlled 0.04 m Stepping Passed (20/20) While 3s SLS + Return Failed (0/20)
1. **Duration Exposure (`0.63 s` vs `3.05 s`):** `mpc_walking_eval.py` completes `SWING` (`0.38 s`) + `PRE_LANDING` (`0.25 s`) in `0.63 s` before lateral drift accumulates. `single_leg_support_eval.py` holds `SINGLE_SUPPORT` for `3.05 s`.
2. **Ankle-Roll Over-Rotation & Saturation in `inverse_dynamics_wbc.py`:**
   High-resolution trace (`t = 4.02..5.00 s`) showed:
   - As `com_x` drifted inward (`+0.016 -> -0.091 m` relative to `rx = +0.072 m`), `err_x = -0.056 m` drove `hip_roll_ff = -0.176 rad` and `ankle_roll_corr = -0.95 * hip_roll_ff - 1.40 * err_x = +0.24 rad` (saturated!).
   - That net `+0.064 rad` ankle over-rotation tilted the stance foot sole onto its outer edge, accelerating `com_x` inward to `-0.186 -> -0.380 m` and rolling `rpy[1]` to `-0.651 -> -0.851 rad` during `IMPACT_SETTLING` / `LOAD_TRANSFER`.
3. **Discontinuous `LOAD_TRANSFER` Target:** `IMPACT_SETTLING` and `LOAD_TRANSFER` had abrupt transitions when `com_x` was already outside the support center.

## 3. Why Isolated Hand (20/20, `141.18 N`) Lifted While Full-Body (0/20, `33.38 N`) Did Not
1. **Grip Force Definition & Magnitude:** Both `isolated_hand_rig.py` and `mujoco_grasp_eval.py` sum `abs(c_force[0])` across finger/thumb pad contacts and take `min(f_left, f_right)` peak during closing. However:
   - `isolated_hand_rig.py` had `kp=65, kv=4` on `j_fingers_prox`/`j_thumb_prox` and `mass=0.30..0.85 kg` with vertical gantry lift (`0.18 m`).
   - `mujoco_grasp_eval.py` used `kp=55` on `aura_mk02.xml` (`1-DOF` coupled finger curl) with `f_max = 55 N` (`mean_opposing_contact_n = 33.38 N`), AND `lift_goal` only commanded `cube_pos + [0, 0, 0.18]` (`z = 1.095 m`) where `r_hand_ee` sagged under payload + arm compliance, yielding net cube lift `< 0.10 m` (`~0.04–0.08 m`) even when the cube was visibly lifted and released (`11/20` release)!
