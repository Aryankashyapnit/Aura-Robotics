# AURA MK-09 — Mechanical Redesign, Dexterous Hands & Engineering Digital Twin Report

**Baseline Checkpoint:** `mk08-baseline` (`032e5b9`)
**Upgrade Summary:** Redesigned opposing-finger robotic hand, isolated pure-contact grasp & 3-second hold validation, whole-body IK regression recovery, lower-body stepping feasibility audit, canonical MJCF/URDF/STL digital twin synchronization, and Anatomy Lab Mechanical Engineering Mode.

---

## 1. Mechanical Audit Findings (MK-08 → MK-09)
- **Root Cause of MK-08 `0/20` Physical Grasping:** The MK-08 MJCF hand (`scripts/export_mjcf.py`) had a `0.013 m` palm-finger clearance (`kp=14`), physically unable to admit or cage the `0.090 m` test cube.
- **URDF Structural Drift:** `scripts/export_urdf.py` previously attached shoulder joints directly to `link_torso` without `origin xyz` transforms or `<visual>`/`<collision>` geometry.
- **Stable-Base IK Regression (`65/100` in MK-08):** Caused by passing `allow_crouch=True` on a locked pelvis and aggressive `0.95` closed-loop sag gain + `0.012` null-space pull.
- **CAD Tooling Availability (Verified):** Blender `5.3` (`C:\Program Files\Blender Foundation\Blender 5.3\blender.exe`), `cadquery`, and `trimesh` are not installed in this environment. Accordingly, `public/models/aura-mk02.glb` was preserved, genuine binary `.stl` CAD inspection meshes (`public/models/aura-hand-assembly.stl`, 144 triangles) were generated in pure Python, and native `.step` B-Rep export is documented as requiring CadQuery/OpenCASCADE (no polygon meshes were renamed to `.step`).

---

## 2. Redesigned Opposing-Finger Hand & Pure-Contact Grasping

### 2.1 Isolated Hand Test Rig (`backend/simulation/isolated_hand_rig.py`)
- **Open Grasp Clearance:** **`0.1575 m`** (accommodating `0.080–0.095 m` cubes with collision-free entry).
- **Actuation & Tactile Control:** Coupled proximal+distal 4-finger bank (`-X`) vs opposable thumb (`+X`) with symmetric `friction="1.8 0.04 0.004"` pads and closed-loop `mj_contactForce` tactile grip-force control (`>= 26–28 N` target, bounded `closure <= 0.78`).
- **20-Trial Independent Pure-Contact Benchmark (No welds, no teleports):**
  - `lift_and_hold_3s_successes`: **`20 / 20` (`100%`)** (`>= 0.10 m` lift + `3.0 s` hold)
  - `release_successes`: **`20 / 20` (`100%`)**
  - `mean_opposing_contact_n`: **`167.83 N`**
  - `mean_hold_slip_m`: **`0.0265 m`**

### 2.2 Full-Body Humanoid Grasping (`backend/simulation/mujoco_grasp_eval.py`)
- Integrated the opposing-pad hand geometry (`kp=55, kv=3.5, forcerange=[-45, 45]`) into `scripts/export_mjcf.py` (`aura_mk02.xml` & `aura_mk01.xml`).
- **20-Trial Full-Body Standing Pure-Contact Benchmark:**
  - `reach_successes`: `10 / 20`
  - `contact_established`: `10 / 20`
  - `opposing_contacts`: `8 / 20`
  - `lift_successes`: `1 / 20` (up from `0 / 20` in MK-08)
  - `falls`: `12 / 20`
  - `mean_ee_error_m`: `0.0992 m`
- **Honest Assessment:** While the isolated hand achieves `20/20` (`100%`) pure-contact lift-and-hold, full-body unsupported standing grasping remains limited by whole-body balance disturbance (`12/20` falls during table-height reaching + lifting). Assisted browser manipulation (`20/20`) continues to be reported separately.

---

## 3. Whole-Body Inverse Kinematics (`backend/controllers/whole_body_ik.py`)
Fixed the MK-08 stable-base regression by disabling leg crouch on fixed pelvis (`allow_crouch=unsupported_standing`), adding `j_r_wrist_roll`, reducing null-space regularization (`0.003`), and tuning sag compensation (`0.55` stable / `0.80` unsupported):
- **Stable-Base Reaching (100 trials):** **`89 / 100` (`89.0%`)**, `0` falls, `mean_ee_error_m = 0.0200 m`, `median = 0.0161 m` (recovered from MK-08's `65 / 100`, `0.0408 m`).
- **Unsupported Standing Reaching (100 trials):** **`61 / 100` (`61.0%`)**, `0` falls, `mean_ee_error_m = 0.0291 m`, `median = 0.0275 m` (`< 0.03 m` target).

---

## 4. Lower-Body Feasibility & Controlled Stepping (`backend/simulation/lower_body_step_rig.py`)
Evaluated strictly through MuJoCo joint actuators (zero artificial root locking or translation):
- **Lateral Weight Transfer:** **PASS** (`left: 551.85 N`, `right: 0.00 N`, `0` falls).
- **Single-Leg Support (0.8 s lift):** **FAIL** (`single_leg_max_clearance_m = 0.0868 m`, `single_leg_fell = True`).
- **2-Step Alternating Gait + Stop (3.0 s):** `steps_completed = 2`, `max_swing_clearance_m = 0.0470 m`, `forward_displacement_m = -0.8887 m`, `gait_fell = True`.
- **Conclusion:** Dynamic bipedal walking remains **unvalidated**; open-loop ankle/hip roll weight-shifting cannot sustain single-leg support without a closed-loop ZMP / capture-point stepping controller. Per MK-09 guidelines, no extended PPO locomotion run was launched.

---

## 5. Canonical Digital Twin & Anatomy Lab Engineering Mode
- **MJCF ↔ URDF Parity (`scripts/export_urdf.py`):** URDF is now parsed directly from `backend/simulation/aura_mk02.xml`, guaranteeing 1:1 parity across all **35 revolute joints**, origins, axes, limits, masses, and visual/collision geometry.
- **CAD Mesh Export (`scripts/export_hand_stl.py`):** Binary STL exported to `public/models/aura-hand-assembly.stl` (`144` triangles) and registered in `public/models/asset-manifest.json` + `docs/DIGITAL_TWIN_SPEC.md`.
- **Anatomy Lab Extension (`src/modules/anatomy/AnatomyLabModule.tsx`):** Added compact Mechanical Engineering Mode with Joint Axes, Colliders, COM & Forces, and Part Labels toggles, `0.1575 m` hand clearance & `LINK_MASS_SPECS` breakdown, and direct STL/GLB download links.

---

## 6. Automated Verification & Build Results
- **Backend Pytest (`pytest backend/tests/test_mujoco_backend.py -v`):** **`12 passed`** (`13.55 s`), covering standing balance, joint limits, FastAPI sync, Gymnasium/PPO, OpenCV + URDF, MK-07 gait/IK, MK-08 dynamic balance/IK, MK-09 hand clearance (`>= 0.11 m`) & pure-contact lift, MJCF/URDF/STL parity, stable standing after hand redesign, and lower-body stepping audit.
- **ESLint (`pnpm lint`):** **`0 errors`**.
- **Vitest (`pnpm test`):** **`10 files, 40 passed`** (`3.35 s`), including `src/tests/mk09Mechanics.test.ts`.
- **Production Build (`pnpm build`):** **`tsc -b && vite build` succeeded** (`1.42 s`).
- **Playwright E2E (`pnpm test:e2e`):** **`5 passed`** (`28.6 s`).
- **Orphaned Vite Processes:** Ports `5173` and `4174` verified clear.
