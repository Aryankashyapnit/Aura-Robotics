"""
Generates synchronized MuJoCo MJCF models (aura_mk02.xml and legacy aura_mk01.xml alias)
matching src/robotics/joints/jointConfig.ts (all 35 joints: 31 body + 4 hand DOFs),
15 link masses from robotSpec.ts, tabletop scene props, contact sensors, and IMU.

Axis alignment between Blender Z-up / MuJoCo (+X left, -Y forward, +Z up)
and Three.js Y-up (+X left, +Z forward, +Y up):
  - Pitch (Three.js +X) -> MJCF axis="1 0 0"
  - Yaw   (Three.js +Y) -> MJCF axis="0 0 1"
  - Roll  (Three.js +Z) -> MJCF axis="0 -1 0"
"""

import os

SIM_DIR = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
    "backend",
    "simulation",
)
OUT_MJCF_MK02 = os.path.join(SIM_DIR, "aura_mk02.xml")
OUT_MJCF_MK01 = os.path.join(SIM_DIR, "aura_mk01.xml")

MJCF_TEMPLATE = """<mujoco model="aura_mk02">
  <compiler angle="radian" coordinate="local" inertiafromgeom="true"/>
  <option timestep="0.002" gravity="0 0 -9.81" integrator="RK4" iterations="50"/>

  <default>
    <joint damping="3.0" armature="0.025" limited="true"/>
    <geom friction="0.95 0.01 0.0001" condim="4" solref="0.012 1.0" solimp="0.9 0.95 0.001" rgba="0.88 0.90 0.92 1"/>
    <position forcerange="-180 180"/>
  </default>

  <worldbody>
    <light pos="0 -1.5 4" dir="0 0.3 -1" diffuse="0.95 0.95 0.95"/>
    <geom name="floor" type="plane" size="10 10 0.1" rgba="0.11 0.13 0.16 1"/>

    <!-- Ergonomic workbench table, calibration cube & hollow tote bin in MuJoCo (-Y forward) -->
    <body name="workbench_table" pos="0 -0.56 0.37">
      <geom name="workbench_top" type="box" pos="0 0 0.345" size="0.44 0.21 0.025" rgba="0.18 0.21 0.25 1"/>
    </body>
    <body name="obj_target_bin" pos="0.08 -0.43 0.785">
      <geom name="bin_floor" type="box" pos="0 0 -0.037" size="0.095 0.095 0.008" rgba="0.12 0.15 0.19 1"/>
      <geom name="bin_wall_front" type="box" pos="0 -0.087 0" size="0.095 0.008 0.045" rgba="0.12 0.15 0.19 1"/>
      <geom name="bin_wall_back" type="box" pos="0 0.087 0" size="0.095 0.008 0.045" rgba="0.12 0.15 0.19 1"/>
      <geom name="bin_wall_left" type="box" pos="0.087 0 0" size="0.008 0.079 0.045" rgba="0.12 0.15 0.19 1"/>
      <geom name="bin_wall_right" type="box" pos="-0.087 0 0" size="0.008 0.079 0.045" rgba="0.12 0.15 0.19 1"/>
    </body>
    <body name="obj_red_cube" pos="-0.20 -0.43 0.785">
      <freejoint name="cube_free"/>
      <geom name="red_cube_geom" type="box" size="0.045 0.045 0.045" mass="0.55" rgba="0.94 0.33 0.31 1"/>
    </body>

    <body name="link_pelvis" pos="0 0 0.910">
      <freejoint name="root_free"/>
      <site name="pelvis_imu_site" pos="0 0 0"/>
      <geom name="pelvis_geom" type="box" size="0.11 0.068 0.055" mass="9.0"/>

      <!-- Waist 3-DOF -->
      <body name="link_torso" pos="0 0 0.075">
        <joint name="j_waist_yaw" type="hinge" axis="0 0 1" range="-0.785 0.785"/>
        <joint name="j_waist_pitch" type="hinge" axis="1 0 0" range="-0.436 0.785"/>
        <joint name="j_waist_roll" type="hinge" axis="0 -1 0" range="-0.384 0.384"/>
        <geom name="torso_geom" type="box" pos="0 0 0.25" size="0.145 0.09 0.21" mass="21.0"/>

        <!-- Neck 2-DOF -->
        <body name="link_head" pos="0 0 0.490">
          <joint name="j_neck_yaw" type="hinge" axis="0 0 1" range="-1.221 1.221"/>
          <joint name="j_neck_pitch" type="hinge" axis="1 0 0" range="-0.558 0.663"/>
          <geom name="head_geom" type="sphere" pos="0 0 0.14" size="0.092" mass="4.5"/>
          <site name="head_cam_site" pos="0 -0.095 0.165"/>
        </body>

        <!-- Left Arm (7 DOF + 2 Hand DOFs) -->
        <body name="link_l_upper_arm" pos="0.225 0 0.415">
          <joint name="j_l_shoulder_pitch" type="hinge" axis="1 0 0" range="-2.88 1.13"/>
          <joint name="j_l_shoulder_roll" type="hinge" axis="0 -1 0" range="-0.262 2.094"/>
          <joint name="j_l_shoulder_yaw" type="hinge" axis="0 0 1" range="-1.571 1.571"/>
          <geom name="l_ua_geom" type="capsule" fromto="0 0 0 0 0 -0.295" size="0.040" mass="3.2"/>
          <body name="link_l_forearm" pos="0 0 -0.295">
            <joint name="j_l_elbow_pitch" type="hinge" axis="1 0 0" range="-2.356 0"/>
            <joint name="j_l_forearm_roll" type="hinge" axis="0 0 1" range="-1.92 1.92"/>
            <geom name="l_fa_geom" type="capsule" fromto="0 0 0 0 0 -0.265" size="0.032" mass="2.1"/>
            <body name="link_l_hand" pos="0 0 -0.265">
              <joint name="j_l_wrist_pitch" type="hinge" axis="1 0 0" range="-1.134 1.134"/>
              <joint name="j_l_wrist_roll" type="hinge" axis="0 -1 0" range="-0.785 0.785"/>
              <geom name="l_hand_geom" type="box" pos="0 0 -0.014" size="0.064 0.036 0.014" mass="0.55"/>
              <site name="l_hand_ee" pos="0 0 -0.080"/>
              <body name="part_l_fingers_assembly" pos="-0.062 0 -0.024">
                <joint name="j_l_fingers_curl" type="hinge" axis="0 -1 0" range="-0.45 0.95"/>
                <geom name="l_fingers_geom" type="box" pos="0 0 -0.032" size="0.010 0.032 0.032" mass="0.08"/>
                <geom name="l_fingers_pad_geom" type="box" pos="0.004 0 -0.062" size="0.010 0.030 0.025" mass="0.06" friction="1.8 0.04 0.004"/>
              </body>
              <body name="part_l_thumb_assembly" pos="0.062 0 -0.024">
                <joint name="j_l_thumb_curl" type="hinge" axis="0 1 0" range="-0.45 0.95"/>
                <geom name="l_thumb_geom" type="box" pos="0 0 -0.032" size="0.010 0.024 0.032" mass="0.07"/>
                <geom name="l_thumb_pad_geom" type="box" pos="-0.004 0 -0.062" size="0.010 0.030 0.025" mass="0.06" friction="1.8 0.04 0.004"/>
              </body>
            </body>
          </body>
        </body>

        <!-- Right Arm (7 DOF + 2 Hand DOFs) -->
        <body name="link_r_upper_arm" pos="-0.225 0 0.415">
          <joint name="j_r_shoulder_pitch" type="hinge" axis="1 0 0" range="-2.88 1.13"/>
          <joint name="j_r_shoulder_roll" type="hinge" axis="0 -1 0" range="-2.094 0.262"/>
          <joint name="j_r_shoulder_yaw" type="hinge" axis="0 0 1" range="-1.571 1.571"/>
          <geom name="r_ua_geom" type="capsule" fromto="0 0 0 0 0 -0.295" size="0.040" mass="3.2"/>
          <body name="link_r_forearm" pos="0 0 -0.295">
            <joint name="j_r_elbow_pitch" type="hinge" axis="1 0 0" range="-2.356 0"/>
            <joint name="j_r_forearm_roll" type="hinge" axis="0 0 1" range="-1.92 1.92"/>
            <geom name="r_fa_geom" type="capsule" fromto="0 0 0 0 0 -0.265" size="0.032" mass="2.1"/>
            <body name="link_r_hand" pos="0 0 -0.265">
              <joint name="j_r_wrist_pitch" type="hinge" axis="1 0 0" range="-1.134 1.134"/>
              <joint name="j_r_wrist_roll" type="hinge" axis="0 -1 0" range="-0.785 0.785"/>
              <geom name="r_hand_geom" type="box" pos="0 0 -0.014" size="0.064 0.036 0.014" mass="0.55"/>
              <site name="r_hand_ee" pos="0 0 -0.080"/>
              <body name="part_r_fingers_assembly" pos="-0.062 0 -0.024">
                <joint name="j_r_fingers_curl" type="hinge" axis="0 -1 0" range="-0.45 0.95"/>
                <geom name="r_fingers_geom" type="box" pos="0 0 -0.032" size="0.010 0.032 0.032" mass="0.08"/>
                <geom name="r_fingers_pad_geom" type="box" pos="0.004 0 -0.062" size="0.010 0.030 0.025" mass="0.06" friction="1.8 0.04 0.004"/>
              </body>
              <body name="part_r_thumb_assembly" pos="0.062 0 -0.024">
                <joint name="j_r_thumb_curl" type="hinge" axis="0 1 0" range="-0.45 0.95"/>
                <geom name="r_thumb_geom" type="box" pos="0 0 -0.032" size="0.010 0.024 0.032" mass="0.07"/>
                <geom name="r_thumb_pad_geom" type="box" pos="-0.004 0 -0.062" size="0.010 0.030 0.025" mass="0.06" friction="1.8 0.04 0.004"/>
              </body>
            </body>
          </body>
        </body>
      </body>

      <!-- Left Leg (6 DOF) -->
      <body name="link_l_thigh" pos="0.105 0 -0.010">
        <joint name="j_l_hip_yaw" type="hinge" axis="0 0 1" range="-0.785 0.785"/>
        <joint name="j_l_hip_roll" type="hinge" axis="0 -1 0" range="-0.436 0.785"/>
        <joint name="j_l_hip_pitch" type="hinge" axis="1 0 0" range="-2.007 0.611"/>
        <geom name="l_thigh_geom" type="capsule" fromto="0 0 0 0 0 -0.420" size="0.052" mass="5.2"/>
        <body name="link_l_shin" pos="0 0 -0.420">
          <joint name="j_l_knee_pitch" type="hinge" axis="1 0 0" range="0 2.356"/>
          <geom name="l_shin_geom" type="capsule" fromto="0 0 0 0 0 -0.405" size="0.044" mass="3.0"/>
          <body name="link_l_foot" pos="0 0 -0.405">
            <joint name="j_l_ankle_pitch" type="hinge" axis="1 0 0" range="-0.977 0.785"/>
            <joint name="j_l_ankle_roll" type="hinge" axis="0 -1 0" range="-0.436 0.436"/>
            <geom name="l_foot_geom" type="box" pos="0 -0.028 -0.0375" size="0.056 0.11 0.0375" mass="0.9"/>
            <site name="l_foot_touch_site" pos="0 -0.028 -0.075" size="0.05 0.10 0.01"/>
          </body>
        </body>
      </body>

      <!-- Right Leg (6 DOF) -->
      <body name="link_r_thigh" pos="-0.105 0 -0.010">
        <joint name="j_r_hip_yaw" type="hinge" axis="0 0 1" range="-0.785 0.785"/>
        <joint name="j_r_hip_roll" type="hinge" axis="0 -1 0" range="-0.785 0.436"/>
        <joint name="j_r_hip_pitch" type="hinge" axis="1 0 0" range="-2.007 0.611"/>
        <geom name="r_thigh_geom" type="capsule" fromto="0 0 0 0 0 -0.420" size="0.052" mass="5.2"/>
        <body name="link_r_shin" pos="0 0 -0.420">
          <joint name="j_r_knee_pitch" type="hinge" axis="1 0 0" range="0 2.356"/>
          <geom name="r_shin_geom" type="capsule" fromto="0 0 0 0 0 -0.405" size="0.044" mass="3.0"/>
          <body name="link_r_foot" pos="0 0 -0.405">
            <joint name="j_r_ankle_pitch" type="hinge" axis="1 0 0" range="-0.977 0.785"/>
            <joint name="j_r_ankle_roll" type="hinge" axis="0 -1 0" range="-0.436 0.436"/>
            <geom name="r_foot_geom" type="box" pos="0 -0.028 -0.0375" size="0.056 0.11 0.0375" mass="0.9"/>
            <site name="r_foot_touch_site" pos="0 -0.028 -0.075" size="0.05 0.10 0.01"/>
          </body>
        </body>
      </body>
    </body>
  </worldbody>

  <sensor>
    <touch name="l_foot_touch" site="l_foot_touch_site"/>
    <touch name="r_foot_touch" site="r_foot_touch_site"/>
    <accelerometer name="pelvis_accel" site="pelvis_imu_site"/>
    <gyro name="pelvis_gyro" site="pelvis_imu_site"/>
    <framequat name="torso_quat" objtype="body" objname="link_torso"/>
  </sensor>

  <actuator>
    <position name="act_waist_yaw" joint="j_waist_yaw" kp="140"/>
    <position name="act_waist_pitch" joint="j_waist_pitch" kp="160"/>
    <position name="act_waist_roll" joint="j_waist_roll" kp="140"/>
    <position name="act_neck_yaw" joint="j_neck_yaw" kp="28"/>
    <position name="act_neck_pitch" joint="j_neck_pitch" kp="28"/>
    <position name="act_l_shoulder_pitch" joint="j_l_shoulder_pitch" kp="95"/>
    <position name="act_l_shoulder_roll" joint="j_l_shoulder_roll" kp="90"/>
    <position name="act_l_shoulder_yaw" joint="j_l_shoulder_yaw" kp="65"/>
    <position name="act_l_elbow_pitch" joint="j_l_elbow_pitch" kp="70"/>
    <position name="act_l_forearm_roll" joint="j_l_forearm_roll" kp="36"/>
    <position name="act_l_wrist_pitch" joint="j_l_wrist_pitch" kp="24"/>
    <position name="act_l_wrist_roll" joint="j_l_wrist_roll" kp="24"/>
    <position name="act_l_fingers_curl" joint="j_l_fingers_curl" kp="55" kv="3.5" forcerange="-45 45"/>
    <position name="act_l_thumb_curl" joint="j_l_thumb_curl" kp="55" kv="3.5" forcerange="-45 45"/>
    <position name="act_r_shoulder_pitch" joint="j_r_shoulder_pitch" kp="95"/>
    <position name="act_r_shoulder_roll" joint="j_r_shoulder_roll" kp="90"/>
    <position name="act_r_shoulder_yaw" joint="j_r_shoulder_yaw" kp="65"/>
    <position name="act_r_elbow_pitch" joint="j_r_elbow_pitch" kp="70"/>
    <position name="act_r_forearm_roll" joint="j_r_forearm_roll" kp="36"/>
    <position name="act_r_wrist_pitch" joint="j_r_wrist_pitch" kp="24"/>
    <position name="act_r_wrist_roll" joint="j_r_wrist_roll" kp="24"/>
    <position name="act_r_fingers_curl" joint="j_r_fingers_curl" kp="55" kv="3.5" forcerange="-45 45"/>
    <position name="act_r_thumb_curl" joint="j_r_thumb_curl" kp="55" kv="3.5" forcerange="-45 45"/>
    <position name="act_l_hip_yaw" joint="j_l_hip_yaw" kp="220" kv="22"/>
    <position name="act_l_hip_roll" joint="j_l_hip_roll" kp="280" kv="28"/>
    <position name="act_l_hip_pitch" joint="j_l_hip_pitch" kp="340" kv="34"/>
    <position name="act_l_knee_pitch" joint="j_l_knee_pitch" kp="340" kv="34"/>
    <position name="act_l_ankle_pitch" joint="j_l_ankle_pitch" kp="320" kv="32"/>
    <position name="act_l_ankle_roll" joint="j_l_ankle_roll" kp="260" kv="26"/>
    <position name="act_r_hip_yaw" joint="j_r_hip_yaw" kp="220" kv="22"/>
    <position name="act_r_hip_roll" joint="j_r_hip_roll" kp="280" kv="28"/>
    <position name="act_r_hip_pitch" joint="j_r_hip_pitch" kp="340" kv="34"/>
    <position name="act_r_knee_pitch" joint="j_r_knee_pitch" kp="340" kv="34"/>
    <position name="act_r_ankle_pitch" joint="j_r_ankle_pitch" kp="320" kv="32"/>
    <position name="act_r_ankle_roll" joint="j_r_ankle_roll" kp="260" kv="26"/>
  </actuator>
</mujoco>
"""


def main() -> None:
    os.makedirs(SIM_DIR, exist_ok=True)
    for out_path in (OUT_MJCF_MK02, OUT_MJCF_MK01):
        with open(out_path, "w", encoding="utf-8") as f:
            f.write(MJCF_TEMPLATE)
    print(f"Exported 35-DOF MJCF model to {OUT_MJCF_MK02} and {OUT_MJCF_MK01}")


if __name__ == "__main__":
    main()
