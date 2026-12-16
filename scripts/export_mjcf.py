"""
Generates an optional MuJoCo MJCF model (backend/simulation/aura_mk01.xml)
with joint names and limits matching src/robotics/joints/jointConfig.ts.
"""

import os

OUT_MJCF = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
    "backend",
    "simulation",
    "aura_mk01.xml",
)

MJCF_TEMPLATE = """<mujoco model="aura_mk01">
  <compiler angle="radian" coordinate="local" inertiafromgeom="true"/>
  <option timestep="0.002" gravity="0 0 -9.81" integrator="RK4"/>

  <default>
    <joint damping="2.5" armature="0.02"/>
    <geom friction="0.85 0.005 0.0001" rgba="0.87 0.89 0.91 1"/>
  </default>

  <worldbody>
    <light pos="0 0 4" dir="0 0 -1" diffuse="0.9 0.9 0.9"/>
    <geom name="floor" type="plane" size="10 10 0.1" rgba="0.1 0.12 0.15 1"/>

    <body name="link_pelvis" pos="0 0 0.910">
      <freejoint name="root_free"/>
      <geom name="pelvis_geom" type="box" size="0.105 0.065 0.05" mass="9.0"/>

      <!-- Waist 3-DOF (Y-up Three.js X/Y/Z mapped to MJCF Y-right/Z-up/X-fwd or matching axis names) -->
      <body name="link_torso" pos="0 0 0.075">
        <joint name="j_waist_yaw" type="hinge" axis="0 0 1" range="-0.785 0.785"/>
        <joint name="j_waist_pitch" type="hinge" axis="1 0 0" range="-0.436 0.785"/>
        <joint name="j_waist_roll" type="hinge" axis="0 1 0" range="-0.384 0.384"/>
        <geom name="torso_geom" type="box" pos="0 0 0.25" size="0.14 0.09 0.20" mass="21.0"/>

        <!-- Neck 2-DOF -->
        <body name="link_head" pos="0 0 0.490">
          <joint name="j_neck_yaw" type="hinge" axis="0 0 1" range="-1.221 1.221"/>
          <joint name="j_neck_pitch" type="hinge" axis="1 0 0" range="-0.558 0.663"/>
          <geom name="head_geom" type="sphere" pos="0 0 0.16" size="0.095" mass="4.5"/>
        </body>

        <!-- Left Arm -->
        <body name="link_l_upper_arm" pos="0.225 0 0.415">
          <joint name="j_l_shoulder_pitch" type="hinge" axis="1 0 0" range="-2.88 1.13"/>
          <joint name="j_l_shoulder_roll" type="hinge" axis="0 1 0" range="-0.26 2.09"/>
          <joint name="j_l_shoulder_yaw" type="hinge" axis="0 0 1" range="-1.57 1.57"/>
          <geom name="l_ua_geom" type="capsule" fromto="0 0 0 0 0 -0.295" size="0.042" mass="3.2"/>
          <body name="link_l_forearm" pos="0 0 -0.295">
            <joint name="j_l_elbow_pitch" type="hinge" axis="1 0 0" range="-2.356 0"/>
            <joint name="j_l_forearm_roll" type="hinge" axis="0 0 1" range="-1.92 1.92"/>
            <geom name="l_fa_geom" type="capsule" fromto="0 0 0 0 0 -0.265" size="0.032" mass="2.1"/>
            <body name="link_l_hand" pos="0 0 -0.265">
              <joint name="j_l_wrist_pitch" type="hinge" axis="1 0 0" range="-1.13 1.13"/>
              <joint name="j_l_wrist_roll" type="hinge" axis="0 1 0" range="-0.785 0.785"/>
              <geom name="l_hand_geom" type="box" pos="0 0 -0.05" size="0.02 0.04 0.06" mass="0.85"/>
            </body>
          </body>
        </body>

        <!-- Right Arm -->
        <body name="link_r_upper_arm" pos="-0.225 0 0.415">
          <joint name="j_r_shoulder_pitch" type="hinge" axis="1 0 0" range="-2.88 1.13"/>
          <joint name="j_r_shoulder_roll" type="hinge" axis="0 1 0" range="-2.09 0.26"/>
          <joint name="j_r_shoulder_yaw" type="hinge" axis="0 0 1" range="-1.57 1.57"/>
          <geom name="r_ua_geom" type="capsule" fromto="0 0 0 0 0 -0.295" size="0.042" mass="3.2"/>
          <body name="link_r_forearm" pos="0 0 -0.295">
            <joint name="j_r_elbow_pitch" type="hinge" axis="1 0 0" range="-2.356 0"/>
            <joint name="j_r_forearm_roll" type="hinge" axis="0 0 1" range="-1.92 1.92"/>
            <geom name="r_fa_geom" type="capsule" fromto="0 0 0 0 0 -0.265" size="0.032" mass="2.1"/>
            <body name="link_r_hand" pos="0 0 -0.265">
              <joint name="j_r_wrist_pitch" type="hinge" axis="1 0 0" range="-1.13 1.13"/>
              <joint name="j_r_wrist_roll" type="hinge" axis="0 1 0" range="-0.785 0.785"/>
              <geom name="r_hand_geom" type="box" pos="0 0 -0.05" size="0.02 0.04 0.06" mass="0.85"/>
            </body>
          </body>
        </body>
      </body>

      <!-- Left Leg -->
      <body name="link_l_thigh" pos="0.105 0 -0.010">
        <joint name="j_l_hip_yaw" type="hinge" axis="0 0 1" range="-0.785 0.785"/>
        <joint name="j_l_hip_roll" type="hinge" axis="0 1 0" range="-0.436 0.785"/>
        <joint name="j_l_hip_pitch" type="hinge" axis="1 0 0" range="-2.007 0.611"/>
        <geom name="l_thigh_geom" type="capsule" fromto="0 0 0 0 0 -0.420" size="0.052" mass="5.2"/>
        <body name="link_l_shin" pos="0 0 -0.420">
          <joint name="j_l_knee_pitch" type="hinge" axis="1 0 0" range="0 2.356"/>
          <geom name="l_shin_geom" type="capsule" fromto="0 0 0 0 0 -0.405" size="0.042" mass="3.0"/>
          <body name="link_l_foot" pos="0 0 -0.405">
            <joint name="j_l_ankle_pitch" type="hinge" axis="1 0 0" range="-0.785 0.785"/>
            <joint name="j_l_ankle_roll" type="hinge" axis="0 1 0" range="-0.436 0.436"/>
            <geom name="l_foot_geom" type="box" pos="0 -0.028 -0.045" size="0.048 0.10 0.030" mass="0.9"/>
          </body>
        </body>
      </body>

      <!-- Right Leg -->
      <body name="link_r_thigh" pos="-0.105 0 -0.010">
        <joint name="j_r_hip_yaw" type="hinge" axis="0 0 1" range="-0.785 0.785"/>
        <joint name="j_r_hip_roll" type="hinge" axis="0 1 0" range="-0.785 0.436"/>
        <joint name="j_r_hip_pitch" type="hinge" axis="1 0 0" range="-2.007 0.611"/>
        <geom name="r_thigh_geom" type="capsule" fromto="0 0 0 0 0 -0.420" size="0.052" mass="5.2"/>
        <body name="link_r_shin" pos="0 0 -0.420">
          <joint name="j_r_knee_pitch" type="hinge" axis="1 0 0" range="0 2.356"/>
          <geom name="r_shin_geom" type="capsule" fromto="0 0 0 0 0 -0.405" size="0.042" mass="3.0"/>
          <body name="link_r_foot" pos="0 0 -0.405">
            <joint name="j_r_ankle_pitch" type="hinge" axis="1 0 0" range="-0.785 0.785"/>
            <joint name="j_r_ankle_roll" type="hinge" axis="0 1 0" range="-0.436 0.436"/>
            <geom name="r_foot_geom" type="box" pos="0 -0.028 -0.045" size="0.048 0.10 0.030" mass="0.9"/>
          </body>
        </body>
      </body>
    </body>
  </worldbody>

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
    <position name="act_r_shoulder_pitch" joint="j_r_shoulder_pitch" kp="95"/>
    <position name="act_r_shoulder_roll" joint="j_r_shoulder_roll" kp="90"/>
    <position name="act_r_shoulder_yaw" joint="j_r_shoulder_yaw" kp="65"/>
    <position name="act_r_elbow_pitch" joint="j_r_elbow_pitch" kp="70"/>
    <position name="act_r_forearm_roll" joint="j_r_forearm_roll" kp="36"/>
    <position name="act_r_wrist_pitch" joint="j_r_wrist_pitch" kp="24"/>
    <position name="act_r_wrist_roll" joint="j_r_wrist_roll" kp="24"/>
    <position name="act_l_hip_yaw" joint="j_l_hip_yaw" kp="130"/>
    <position name="act_l_hip_roll" joint="j_l_hip_roll" kp="150"/>
    <position name="act_l_hip_pitch" joint="j_l_hip_pitch" kp="180"/>
    <position name="act_l_knee_pitch" joint="j_l_knee_pitch" kp="180"/>
    <position name="act_l_ankle_pitch" joint="j_l_ankle_pitch" kp="95"/>
    <position name="act_l_ankle_roll" joint="j_l_ankle_roll" kp="80"/>
    <position name="act_r_hip_yaw" joint="j_r_hip_yaw" kp="130"/>
    <position name="act_r_hip_roll" joint="j_r_hip_roll" kp="150"/>
    <position name="act_r_hip_pitch" joint="j_r_hip_pitch" kp="180"/>
    <position name="act_r_knee_pitch" joint="j_r_knee_pitch" kp="180"/>
    <position name="act_r_ankle_pitch" joint="j_r_ankle_pitch" kp="95"/>
    <position name="act_r_ankle_roll" joint="j_r_ankle_roll" kp="80"/>
  </actuator>
</mujoco>
"""


def main() -> None:
    os.makedirs(os.path.dirname(OUT_MJCF), exist_ok=True)
    with open(OUT_MJCF, "w", encoding="utf-8") as f:
        f.write(MJCF_TEMPLATE)
    print(f"Exported MJCF model to {OUT_MJCF}")


if __name__ == "__main__":
    main()
