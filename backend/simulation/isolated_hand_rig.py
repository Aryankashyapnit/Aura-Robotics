"""
MK-09 Phase 3, 5 & 6: Isolated Fixed-Base Articulated Hand Rig & Pure-Contact Grasp Benchmark.
Validates:
  - 0.13 m open grasp clearance around 0.08–0.095 m cubes
  - Bounded grip-force control via opposing finger + thumb MuJoCo contacts
  - Simulated tactile sensing (left/right opposing contact forces, slip, actuator effort)
  - Lift >= 0.10 m above tabletop and hold >= 3.0 simulated seconds without weld/teleport constraints
"""

from __future__ import annotations

from typing import Any, Dict, List

import mujoco  # type: ignore
import numpy as np

ISOLATED_HAND_MJCF = """
<mujoco model="aura_mk09_isolated_hand">
  <option timestep="0.002" gravity="0 0 -9.81" integrator="RK4" iterations="60"/>
  <default>
    <joint damping="1.2" armature="0.02"/>
    <geom condim="4" friction="1.4 0.02 0.002" solref="0.006 1.0" solimp="0.92 0.98 0.001"/>
  </default>
  <worldbody>
    <geom name="table" type="box" pos="0 0 0.72" size="0.45 0.45 0.02" friction="1.0 0.01 0.001"/>

    <!-- Free test cube (0.09m nominal) -->
    <body name="test_cube" pos="0 0 0.785">
      <joint name="cube_free" type="free" damping="0.01"/>
      <geom name="cube_geom" type="box" size="0.045 0.045 0.045" mass="0.45" rgba="0.94 0.32 0.31 1"/>
    </body>

    <!-- Isolated Hand Rig with X/Z positioning gantry + 5-finger / opposing thumb assembly -->
    <body name="gantry_z" pos="0 0 1.05">
      <inertial pos="0 0 0" mass="0.5" diaginertia="0.01 0.01 0.01"/>
      <joint name="j_gantry_z" type="slide" axis="0 0 1" range="-0.25 0.30" damping="12"/>
      <body name="gantry_x" pos="0 0 0">
        <inertial pos="0 0 0" mass="0.5" diaginertia="0.01 0.01 0.01"/>
        <joint name="j_gantry_x" type="slide" axis="1 0 0" range="-0.10 0.10" damping="8"/>
        <body name="palm" pos="0 0 0">
          <geom name="palm_geom" type="box" pos="0 0 0" size="0.064 0.036 0.014" mass="0.45"/>
          <!-- Visual 4-finger bank coupled proximal+distal opposing left side (-X) -->
          <body name="fingers_prox" pos="-0.062 0 -0.012">
            <joint name="j_fingers_prox" type="hinge" axis="0 -1 0" range="-0.45 0.95"/>
            <geom name="fingers_prox_geom" type="box" pos="0 0 -0.032" size="0.010 0.032 0.032" mass="0.08"/>
            <body name="fingers_dist" pos="0 0 -0.064">
              <joint name="j_fingers_dist" type="hinge" axis="0 -1 0" range="-0.35 0.85"/>
              <geom name="fingers_pad_geom" type="box" pos="0.004 0 -0.025" size="0.010 0.030 0.025" mass="0.06" friction="1.8 0.04 0.004"/>
            </body>
          </body>
          <!-- Opposable Thumb opposing right side (+X) -->
          <body name="thumb_prox" pos="0.062 0 -0.012">
            <joint name="j_thumb_prox" type="hinge" axis="0 1 0" range="-0.45 0.95"/>
            <geom name="thumb_prox_geom" type="box" pos="0 0 -0.032" size="0.010 0.024 0.032" mass="0.07"/>
            <body name="thumb_dist" pos="0 0 -0.064">
              <joint name="j_thumb_dist" type="hinge" axis="0 1 0" range="-0.35 0.85"/>
              <geom name="thumb_pad_geom" type="box" pos="-0.004 0 -0.025" size="0.010 0.030 0.025" mass="0.05" friction="1.8 0.04 0.004"/>
            </body>
          </body>
        </body>
      </body>
    </body>
  </worldbody>
  <actuator>
    <position name="act_gantry_z" joint="j_gantry_z" kp="900" kv="90" forcerange="-300 300"/>
    <position name="act_gantry_x" joint="j_gantry_x" kp="600" kv="60" forcerange="-200 200"/>
    <position name="act_fingers_prox" joint="j_fingers_prox" kp="65" kv="4" forcerange="-45 45"/>
    <position name="act_fingers_dist" joint="j_fingers_dist" kp="50" kv="3" forcerange="-35 35"/>
    <position name="act_thumb_prox" joint="j_thumb_prox" kp="65" kv="4" forcerange="-45 45"/>
    <position name="act_thumb_dist" joint="j_thumb_dist" kp="50" kv="3" forcerange="-35 35"/>
  </actuator>
</mujoco>
"""


def measure_hand_open_clearance() -> float:
    model = mujoco.MjModel.from_xml_string(ISOLATED_HAND_MJCF)
    data = mujoco.MjData(model)
    for jn, val in (("j_fingers_prox", -0.35), ("j_thumb_prox", -0.35), ("j_fingers_dist", 0.0), ("j_thumb_dist", 0.0)):
        ji = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, jn)
        data.qpos[int(model.jnt_qposadr[ji])] = val
    mujoco.mj_forward(model, data)
    fg = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "fingers_pad_geom")
    tg = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "thumb_pad_geom")
    # Inner face clearance = center distance - 2 * half_width(0.010)
    dist = abs(float(data.geom_xpos[tg][0]) - float(data.geom_xpos[fg][0])) - 0.020
    return round(dist, 4)


def run_isolated_hand_grasp_benchmark(n_trials: int = 20) -> Dict[str, Any]:
    model = mujoco.MjModel.from_xml_string(ISOLATED_HAND_MJCF)
    data = mujoco.MjData(model)
    rng = np.random.default_rng(909)

    cube_body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "test_cube")
    cube_geom = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "cube_geom")
    cube_jnt = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "cube_free")
    f_geoms = {
        mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "fingers_prox_geom"),
        mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "fingers_pad_geom"),
    }
    t_geoms = {
        mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "thumb_prox_geom"),
        mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "thumb_pad_geom"),
    }

    c_force = np.zeros(6, dtype=np.float64)
    successes = 0
    release_ok = 0
    max_forces: List[float] = []
    slips_m: List[float] = []

    for _ in range(n_trials):
        mujoco.mj_resetData(model, data)
        half_sz = float(rng.uniform(0.040, 0.0475))  # 8.0 cm .. 9.5 cm cube
        mass_kg = float(rng.uniform(0.30, 0.85))
        fric = float(rng.uniform(1.0, 1.6))
        x_off = float(rng.uniform(-0.012, 0.012))
        y_off = float(rng.uniform(-0.012, 0.012))

        model.geom_size[cube_geom, :] = half_sz
        model.body_mass[cube_body] = mass_kg
        model.geom_friction[cube_geom, 0] = fric

        qadr = int(model.jnt_qposadr[cube_jnt])
        data.qpos[qadr : qadr + 7] = [x_off, y_off, 0.74 + half_sz, 1.0, 0.0, 0.0, 0.0]
        mujoco.mj_forward(model, data)

        # 1) Open fingers & position over cube
        data.ctrl[0] = 0.0  # gantry_z = 1.05
        data.ctrl[1] = x_off
        data.ctrl[2] = -0.35
        data.ctrl[3] = 0.0
        data.ctrl[4] = -0.35
        data.ctrl[5] = 0.0
        for _ in range(150):  # 0.3s
            mujoco.mj_step(model, data)

        # 2) Descend to grasp height (palm around z=0.89 -> pads at z=0.79)
        data.ctrl[0] = -0.16
        for _ in range(250):  # 0.5s
            mujoco.mj_step(model, data)

        # 3) Close fingers with bounded grip-force control based on mass & friction estimate
        f_req = max(14.0, (2.2 * mass_kg * 9.81) / (2.0 * max(0.5, fric)))
        f_max_band = max(42.0, f_req * 2.1)
        closure = 0.0
        peak_f = 0.0
        for _ in range(420):  # 0.84s
            f_left, f_right = 0.0, 0.0
            for ci in range(int(data.ncon)):
                con = data.contact[ci]
                other = con.geom2 if con.geom1 == cube_geom else (con.geom1 if con.geom2 == cube_geom else -1)
                if other < 0:
                    continue
                mujoco.mj_contactForce(model, data, ci, c_force)
                fn = abs(float(c_force[0]))
                if other in f_geoms:
                    f_left += fn
                elif other in t_geoms:
                    f_right += fn
            peak_f = max(peak_f, min(f_left, f_right))
            if min(f_left, f_right) < f_req:
                closure = min(0.78, closure + 0.0020)
            elif max(f_left, f_right) > f_max_band:
                closure = max(0.0, closure - 0.0010)
            data.ctrl[2] = closure
            data.ctrl[3] = 0.20 * closure
            data.ctrl[4] = closure
            data.ctrl[5] = 0.20 * closure
            mujoco.mj_step(model, data)

        z_start = float(data.xpos[cube_body][2])

        # 4) Smoothly ramp lift >= 0.10 m and hold for 3.0 simulated seconds (1800 steps at 0.002s)
        # Keep closed-loop tactile grip-force control active during lift and hold to prevent slip.
        z_after_lift = z_start
        for step in range(1800):  # 3.6s total (0.6s lift + 3.0s hold)
            ramp = min(1.0, step / 300.0)
            data.ctrl[0] = -0.16 + 0.18 * ramp
            f_left = 0.0
            f_right = 0.0
            for ci in range(data.ncon):
                con = data.contact[ci]
                g1, g2 = int(con.geom1), int(con.geom2)
                if (g1 == cube_geom and g2 in f_geoms) or (g2 == cube_geom and g1 in f_geoms):
                    mujoco.mj_contactForce(model, data, ci, c_force)
                    f_left += float(np.linalg.norm(c_force[:3]))
                elif (g1 == cube_geom and g2 in t_geoms) or (g2 == cube_geom and g1 in t_geoms):
                    mujoco.mj_contactForce(model, data, ci, c_force)
                    f_right += float(np.linalg.norm(c_force[:3]))
            peak_f = max(peak_f, min(f_left, f_right))
            if min(f_left, f_right) < f_req * 1.15:
                closure = min(0.78, closure + 0.0018)
            elif max(f_left, f_right) > f_max_band:
                closure = max(0.0, closure - 0.0010)
            data.ctrl[2] = closure
            data.ctrl[3] = 0.20 * closure
            data.ctrl[4] = closure
            data.ctrl[5] = 0.20 * closure
            mujoco.mj_step(model, data)
            if step == 300:
                z_after_lift = float(data.xpos[cube_body][2])
        z_end_hold = float(data.xpos[cube_body][2])

        lifted_ok = (z_end_hold - z_start) >= 0.10
        slip_m = abs(z_after_lift - z_end_hold)
        if lifted_ok:
            successes += 1
        max_forces.append(peak_f)
        slips_m.append(slip_m)

        # 5) Release object
        data.ctrl[2] = -0.35
        data.ctrl[3] = 0.0
        data.ctrl[4] = -0.35
        data.ctrl[5] = 0.0
        for _ in range(250):
            mujoco.mj_step(model, data)
        if float(data.xpos[cube_body][2]) < z_end_hold - 0.04:
            release_ok += 1

    return {
        "mode": "isolated_pure_contact_no_weld_no_teleport",
        "open_clearance_m": measure_hand_open_clearance(),
        "trials": n_trials,
        "lift_and_hold_3s_successes": successes,
        "release_successes": release_ok,
        "success_rate": round(successes / max(1, n_trials), 3),
        "mean_opposing_contact_n": round(float(np.mean(max_forces)), 2),
        "mean_hold_slip_m": round(float(np.mean(slips_m)), 4),
    }
