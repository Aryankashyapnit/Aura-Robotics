# AURA MK-12.1 — Root-Cause & Ablation Report

**Baseline Commit:** `ded3d19` (MK-12)

## 1. Alternating Two-Step `DOUBLE_SUPPORT_RECOVERY` Failure (`0/20`)
Tracing `mpc_walking_eval.py` across `t = 2.42..5.43 s` revealed the exact failure mechanism:
1. **Premature Step-2 Initiation Without Recentering:** After Step 1 (`left` stance, `right` step), `DOUBLE_SUPPORT` exited after only `min_s = 0.10 s` while `com_x` was still at **`+0.115 m`** (`grf = (605 N, 45 N)`, `rpy[1] = +0.517 rad`) instead of centered near `0.0 m`.
2. **Excessive Lateral Momentum Into Step 2:** Launching `WEIGHT_TRANSFER` toward `-0.074 m` from `+0.115 m` accelerated COM across `0.19 m` in `0.8 s` (`-0.23 m/s` lateral velocity), causing COM to overshoot the right stance foot (`-0.105 m`) to `-0.142 -> -0.344 m` (`rpy[1] = -0.885 rad`) while the left swing foot never touched down (`grf_left = 0 N`).
3. **Fix:** Gate Step 2 initiation on **centered, settled double-support** (`|com_x - mid_x| < 0.030 m`, `|vel_x| < 0.06 m/s`, `min(grf_l, grf_r) > 150 N`) with `LOAD_TRANSFER` + `DOUBLE_SUPPORT_RECOVERY` settling.

## 2. Full-Body Manipulation Fall Regression (`1/20` MK-11 → `8/20` MK-12) & `0.10 m` Lift Bottleneck
Controlled ablation (`task-3335`, 10 trials without `sag` loop vs `mujoco_grasp_eval.py` with `sag` loop):
1. **Table-Contact `sag` Feedback Induced `8/20` Falls:** Without `sag` pushing into the workbench during contact, falls dropped to **`0 / 10`**. With `sag` active during `desc`, whenever the hand grazed `workbench_top` (`z = 0.87 m`), `sag` integrated into the table surface, pitching/toppling the robot (`8/20` falls).
2. **Why `lift_and_hold_3s_successes` Was `1/20`:**
   - Without `sag` Z/Y alignment, `r_hand_ee` under gravity sagged `~0.04–0.05 m` above/behind the cube (`m = 0.35..0.57 kg`), missing the cube center (`dz = 0.000 m` on 9/10 trials without sag), while `T2` (`m = 0.25 kg`) lifted `0.083 m`.
   - **Fix:** Apply **table-safe pre-grasp/grasp gravity-sag compensation** (`sag_z` clamped so `ee_z >= 0.895 m` above the `0.87 m` table, zero downward table pushing), align `r_hand_ee` at `cube_z + 0.005 m` (`25 N` bounded grip), and lift to `cube_pos + [0, 0, 0.25]` with payload gravity compensation!
