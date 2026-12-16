import type { JointDefinition, PoseMap, PosePreset } from '@/types/robotics';

export const DEG_TO_RAD = Math.PI / 180;
export const RAD_TO_DEG = 180 / Math.PI;

export function deg(degrees: number): number {
  return degrees * DEG_TO_RAD;
}

export function radToDeg(radians: number): number {
  return radians * RAD_TO_DEG;
}

/**
 * Authoritative 35-DOF mechanical joint specification for AURA MK-01.
 * Every joint ID maps 1-to-1 to a single-axis pivot node in public/models/aura-mk01.glb.
 * Coordinate frame in Three.js (Y-up, robot facing +Z):
 *   x = pitch (lateral axis), y = yaw (vertical axis), z = roll (anteroposterior axis)
 */
export const JOINT_DEFINITIONS: JointDefinition[] = [
  // Head & Neck (2 DOF)
  {
    id: 'j_neck_yaw',
    label: 'Neck Yaw',
    category: 'Head & Neck',
    parentLink: 'link_torso',
    childLink: 'j_neck_pitch',
    axis: 'y',
    minAngle: deg(-70),
    maxAngle: deg(70),
    defaultAngle: 0,
    maxVelocity: 3.5,
    defaultMotorStrength: 28,
    defaultDamping: 2.4,
  },
  {
    id: 'j_neck_pitch',
    label: 'Neck Pitch',
    category: 'Head & Neck',
    parentLink: 'j_neck_yaw',
    childLink: 'link_head',
    axis: 'x',
    minAngle: deg(-32),
    maxAngle: deg(38),
    defaultAngle: 0,
    maxVelocity: 3.2,
    defaultMotorStrength: 28,
    defaultDamping: 2.4,
  },

  // Spine & Waist (3 DOF)
  {
    id: 'j_waist_yaw',
    label: 'Waist Yaw',
    category: 'Spine & Waist',
    parentLink: 'link_pelvis',
    childLink: 'j_waist_pitch',
    axis: 'y',
    minAngle: deg(-45),
    maxAngle: deg(45),
    defaultAngle: 0,
    maxVelocity: 2.8,
    defaultMotorStrength: 140,
    defaultDamping: 12,
  },
  {
    id: 'j_waist_pitch',
    label: 'Waist Pitch',
    category: 'Spine & Waist',
    parentLink: 'j_waist_yaw',
    childLink: 'j_waist_roll',
    axis: 'x',
    minAngle: deg(-25),
    maxAngle: deg(45),
    defaultAngle: 0,
    maxVelocity: 2.4,
    defaultMotorStrength: 160,
    defaultDamping: 14,
  },
  {
    id: 'j_waist_roll',
    label: 'Waist Roll',
    category: 'Spine & Waist',
    parentLink: 'j_waist_pitch',
    childLink: 'link_torso',
    axis: 'z',
    minAngle: deg(-22),
    maxAngle: deg(22),
    defaultAngle: 0,
    maxVelocity: 2.2,
    defaultMotorStrength: 140,
    defaultDamping: 12,
  },

  // Left Arm (7 DOF)
  {
    id: 'j_l_shoulder_pitch',
    label: 'L Shoulder Pitch',
    category: 'Left Arm',
    parentLink: 'link_torso',
    childLink: 'j_l_shoulder_roll',
    axis: 'x',
    minAngle: deg(-165),
    maxAngle: deg(65),
    defaultAngle: deg(-6),
    maxVelocity: 4.0,
    defaultMotorStrength: 95,
    defaultDamping: 6.5,
    mirrorPartnerId: 'j_r_shoulder_pitch',
    mirrorSign: 1,
  },
  {
    id: 'j_l_shoulder_roll',
    label: 'L Shoulder Roll',
    category: 'Left Arm',
    parentLink: 'j_l_shoulder_pitch',
    childLink: 'j_l_shoulder_yaw',
    axis: 'z',
    minAngle: deg(-15),
    maxAngle: deg(120),
    defaultAngle: deg(7),
    maxVelocity: 3.8,
    defaultMotorStrength: 90,
    defaultDamping: 6.0,
    mirrorPartnerId: 'j_r_shoulder_roll',
    mirrorSign: -1,
  },
  {
    id: 'j_l_shoulder_yaw',
    label: 'L Shoulder Yaw',
    category: 'Left Arm',
    parentLink: 'j_l_shoulder_roll',
    childLink: 'link_l_upper_arm',
    axis: 'y',
    minAngle: deg(-90),
    maxAngle: deg(90),
    defaultAngle: 0,
    maxVelocity: 4.2,
    defaultMotorStrength: 65,
    defaultDamping: 4.5,
    mirrorPartnerId: 'j_r_shoulder_yaw',
    mirrorSign: -1,
  },
  {
    id: 'j_l_elbow_pitch',
    label: 'L Elbow Flexion',
    category: 'Left Arm',
    parentLink: 'link_l_upper_arm',
    childLink: 'j_l_forearm_roll',
    axis: 'x',
    minAngle: deg(-135),
    maxAngle: deg(0),
    defaultAngle: deg(-14),
    maxVelocity: 4.8,
    defaultMotorStrength: 70,
    defaultDamping: 4.5,
    mirrorPartnerId: 'j_r_elbow_pitch',
    mirrorSign: 1,
  },
  {
    id: 'j_l_forearm_roll',
    label: 'L Forearm Rotation',
    category: 'Left Arm',
    parentLink: 'j_l_elbow_pitch',
    childLink: 'link_l_forearm',
    axis: 'y',
    minAngle: deg(-110),
    maxAngle: deg(110),
    defaultAngle: 0,
    maxVelocity: 5.5,
    defaultMotorStrength: 36,
    defaultDamping: 2.5,
    mirrorPartnerId: 'j_r_forearm_roll',
    mirrorSign: -1,
  },
  {
    id: 'j_l_wrist_pitch',
    label: 'L Wrist Pitch',
    category: 'Left Arm',
    parentLink: 'link_l_forearm',
    childLink: 'j_l_wrist_roll',
    axis: 'x',
    minAngle: deg(-65),
    maxAngle: deg(65),
    defaultAngle: 0,
    maxVelocity: 6.0,
    defaultMotorStrength: 24,
    defaultDamping: 1.8,
    mirrorPartnerId: 'j_r_wrist_pitch',
    mirrorSign: 1,
  },
  {
    id: 'j_l_wrist_roll',
    label: 'L Wrist Roll',
    category: 'Left Arm',
    parentLink: 'j_l_wrist_pitch',
    childLink: 'link_l_hand',
    axis: 'z',
    minAngle: deg(-45),
    maxAngle: deg(45),
    defaultAngle: 0,
    maxVelocity: 6.0,
    defaultMotorStrength: 24,
    defaultDamping: 1.8,
    mirrorPartnerId: 'j_r_wrist_roll',
    mirrorSign: -1,
  },

  // Right Arm (7 DOF)
  {
    id: 'j_r_shoulder_pitch',
    label: 'R Shoulder Pitch',
    category: 'Right Arm',
    parentLink: 'link_torso',
    childLink: 'j_r_shoulder_roll',
    axis: 'x',
    minAngle: deg(-165),
    maxAngle: deg(65),
    defaultAngle: deg(-6),
    maxVelocity: 4.0,
    defaultMotorStrength: 95,
    defaultDamping: 6.5,
    mirrorPartnerId: 'j_l_shoulder_pitch',
    mirrorSign: 1,
  },
  {
    id: 'j_r_shoulder_roll',
    label: 'R Shoulder Roll',
    category: 'Right Arm',
    parentLink: 'j_r_shoulder_pitch',
    childLink: 'j_r_shoulder_yaw',
    axis: 'z',
    minAngle: deg(-120),
    maxAngle: deg(15),
    defaultAngle: deg(-7),
    maxVelocity: 3.8,
    defaultMotorStrength: 90,
    defaultDamping: 6.0,
    mirrorPartnerId: 'j_l_shoulder_roll',
    mirrorSign: -1,
  },
  {
    id: 'j_r_shoulder_yaw',
    label: 'R Shoulder Yaw',
    category: 'Right Arm',
    parentLink: 'j_r_shoulder_roll',
    childLink: 'link_r_upper_arm',
    axis: 'y',
    minAngle: deg(-90),
    maxAngle: deg(90),
    defaultAngle: 0,
    maxVelocity: 4.2,
    defaultMotorStrength: 65,
    defaultDamping: 4.5,
    mirrorPartnerId: 'j_l_shoulder_yaw',
    mirrorSign: -1,
  },
  {
    id: 'j_r_elbow_pitch',
    label: 'R Elbow Flexion',
    category: 'Right Arm',
    parentLink: 'link_r_upper_arm',
    childLink: 'j_r_forearm_roll',
    axis: 'x',
    minAngle: deg(-135),
    maxAngle: deg(0),
    defaultAngle: deg(-14),
    maxVelocity: 4.8,
    defaultMotorStrength: 70,
    defaultDamping: 4.5,
    mirrorPartnerId: 'j_l_elbow_pitch',
    mirrorSign: 1,
  },
  {
    id: 'j_r_forearm_roll',
    label: 'R Forearm Rotation',
    category: 'Right Arm',
    parentLink: 'j_r_elbow_pitch',
    childLink: 'link_r_forearm',
    axis: 'y',
    minAngle: deg(-110),
    maxAngle: deg(110),
    defaultAngle: 0,
    maxVelocity: 5.5,
    defaultMotorStrength: 36,
    defaultDamping: 2.5,
    mirrorPartnerId: 'j_l_forearm_roll',
    mirrorSign: -1,
  },
  {
    id: 'j_r_wrist_pitch',
    label: 'R Wrist Pitch',
    category: 'Right Arm',
    parentLink: 'link_r_forearm',
    childLink: 'j_r_wrist_roll',
    axis: 'x',
    minAngle: deg(-65),
    maxAngle: deg(65),
    defaultAngle: 0,
    maxVelocity: 6.0,
    defaultMotorStrength: 24,
    defaultDamping: 1.8,
    mirrorPartnerId: 'j_l_wrist_pitch',
    mirrorSign: 1,
  },
  {
    id: 'j_r_wrist_roll',
    label: 'R Wrist Roll',
    category: 'Right Arm',
    parentLink: 'j_r_wrist_pitch',
    childLink: 'link_r_hand',
    axis: 'z',
    minAngle: deg(-45),
    maxAngle: deg(45),
    defaultAngle: 0,
    maxVelocity: 6.0,
    defaultMotorStrength: 24,
    defaultDamping: 1.8,
    mirrorPartnerId: 'j_l_wrist_roll',
    mirrorSign: -1,
  },

  // Left Leg (6 DOF)
  {
    id: 'j_l_hip_yaw',
    label: 'L Hip Yaw',
    category: 'Left Leg',
    parentLink: 'link_pelvis',
    childLink: 'j_l_hip_roll',
    axis: 'y',
    minAngle: deg(-45),
    maxAngle: deg(45),
    defaultAngle: 0,
    maxVelocity: 3.0,
    defaultMotorStrength: 130,
    defaultDamping: 10,
    mirrorPartnerId: 'j_r_hip_yaw',
    mirrorSign: -1,
  },
  {
    id: 'j_l_hip_roll',
    label: 'L Hip Roll',
    category: 'Left Leg',
    parentLink: 'j_l_hip_yaw',
    childLink: 'j_l_hip_pitch',
    axis: 'z',
    minAngle: deg(-25),
    maxAngle: deg(45),
    defaultAngle: 0,
    maxVelocity: 3.0,
    defaultMotorStrength: 150,
    defaultDamping: 12,
    mirrorPartnerId: 'j_r_hip_roll',
    mirrorSign: -1,
  },
  {
    id: 'j_l_hip_pitch',
    label: 'L Hip Pitch',
    category: 'Left Leg',
    parentLink: 'j_l_hip_roll',
    childLink: 'link_l_thigh',
    axis: 'x',
    minAngle: deg(-115),
    maxAngle: deg(35),
    defaultAngle: 0,
    maxVelocity: 3.6,
    defaultMotorStrength: 180,
    defaultDamping: 14,
    mirrorPartnerId: 'j_r_hip_pitch',
    mirrorSign: 1,
  },
  {
    id: 'j_l_knee_pitch',
    label: 'L Knee Flexion',
    category: 'Left Leg',
    parentLink: 'link_l_thigh',
    childLink: 'link_l_shin',
    axis: 'x',
    minAngle: deg(0),
    maxAngle: deg(135),
    defaultAngle: 0,
    maxVelocity: 4.2,
    defaultMotorStrength: 180,
    defaultDamping: 14,
    mirrorPartnerId: 'j_r_knee_pitch',
    mirrorSign: 1,
  },
  {
    id: 'j_l_ankle_pitch',
    label: 'L Ankle Pitch',
    category: 'Left Leg',
    parentLink: 'link_l_shin',
    childLink: 'j_l_ankle_roll',
    axis: 'x',
    minAngle: deg(-56),
    maxAngle: deg(45),
    defaultAngle: 0,
    maxVelocity: 4.0,
    defaultMotorStrength: 95,
    defaultDamping: 8,
    mirrorPartnerId: 'j_r_ankle_pitch',
    mirrorSign: 1,
  },
  {
    id: 'j_l_ankle_roll',
    label: 'L Ankle Roll',
    category: 'Left Leg',
    parentLink: 'j_l_ankle_pitch',
    childLink: 'link_l_foot',
    axis: 'z',
    minAngle: deg(-25),
    maxAngle: deg(25),
    defaultAngle: 0,
    maxVelocity: 3.8,
    defaultMotorStrength: 80,
    defaultDamping: 6.5,
    mirrorPartnerId: 'j_r_ankle_roll',
    mirrorSign: -1,
  },

  // Right Leg (6 DOF)
  {
    id: 'j_r_hip_yaw',
    label: 'R Hip Yaw',
    category: 'Right Leg',
    parentLink: 'link_pelvis',
    childLink: 'j_r_hip_roll',
    axis: 'y',
    minAngle: deg(-45),
    maxAngle: deg(45),
    defaultAngle: 0,
    maxVelocity: 3.0,
    defaultMotorStrength: 130,
    defaultDamping: 10,
    mirrorPartnerId: 'j_l_hip_yaw',
    mirrorSign: -1,
  },
  {
    id: 'j_r_hip_roll',
    label: 'R Hip Roll',
    category: 'Right Leg',
    parentLink: 'j_r_hip_yaw',
    childLink: 'j_r_hip_pitch',
    axis: 'z',
    minAngle: deg(-45),
    maxAngle: deg(25),
    defaultAngle: 0,
    maxVelocity: 3.0,
    defaultMotorStrength: 150,
    defaultDamping: 12,
    mirrorPartnerId: 'j_l_hip_roll',
    mirrorSign: -1,
  },
  {
    id: 'j_r_hip_pitch',
    label: 'R Hip Pitch',
    category: 'Right Leg',
    parentLink: 'j_r_hip_roll',
    childLink: 'link_r_thigh',
    axis: 'x',
    minAngle: deg(-115),
    maxAngle: deg(35),
    defaultAngle: 0,
    maxVelocity: 3.6,
    defaultMotorStrength: 180,
    defaultDamping: 14,
    mirrorPartnerId: 'j_l_hip_pitch',
    mirrorSign: 1,
  },
  {
    id: 'j_r_knee_pitch',
    label: 'R Knee Flexion',
    category: 'Right Leg',
    parentLink: 'link_r_thigh',
    childLink: 'link_r_shin',
    axis: 'x',
    minAngle: deg(0),
    maxAngle: deg(135),
    defaultAngle: 0,
    maxVelocity: 4.2,
    defaultMotorStrength: 180,
    defaultDamping: 14,
    mirrorPartnerId: 'j_l_knee_pitch',
    mirrorSign: 1,
  },
  {
    id: 'j_r_ankle_pitch',
    label: 'R Ankle Pitch',
    category: 'Right Leg',
    parentLink: 'link_r_shin',
    childLink: 'j_r_ankle_roll',
    axis: 'x',
    minAngle: deg(-56),
    maxAngle: deg(45),
    defaultAngle: 0,
    maxVelocity: 4.0,
    defaultMotorStrength: 95,
    defaultDamping: 8,
    mirrorPartnerId: 'j_l_ankle_pitch',
    mirrorSign: 1,
  },
  {
    id: 'j_r_ankle_roll',
    label: 'R Ankle Roll',
    category: 'Right Leg',
    parentLink: 'j_r_ankle_pitch',
    childLink: 'link_r_foot',
    axis: 'z',
    minAngle: deg(-25),
    maxAngle: deg(25),
    defaultAngle: 0,
    maxVelocity: 3.8,
    defaultMotorStrength: 80,
    defaultDamping: 6.5,
    mirrorPartnerId: 'j_l_ankle_roll',
    mirrorSign: -1,
  },

  // Articulated Mechanical Hands (4 DOF)
  {
    id: 'j_l_fingers_curl',
    label: 'L Fingers Curl',
    category: 'Hands & Fingers',
    parentLink: 'link_l_hand',
    childLink: 'part_l_fingers_assembly',
    axis: 'z',
    minAngle: deg(-85),
    maxAngle: deg(10),
    defaultAngle: deg(-10),
    maxVelocity: 6.5,
    defaultMotorStrength: 14,
    defaultDamping: 1.0,
    mirrorPartnerId: 'j_r_fingers_curl',
    mirrorSign: -1,
  },
  {
    id: 'j_l_thumb_curl',
    label: 'L Thumb Curl',
    category: 'Hands & Fingers',
    parentLink: 'link_l_hand',
    childLink: 'part_l_thumb_assembly',
    axis: 'z',
    minAngle: deg(-65),
    maxAngle: deg(15),
    defaultAngle: deg(-8),
    maxVelocity: 6.5,
    defaultMotorStrength: 12,
    defaultDamping: 1.0,
    mirrorPartnerId: 'j_r_thumb_curl',
    mirrorSign: -1,
  },
  {
    id: 'j_r_fingers_curl',
    label: 'R Fingers Curl',
    category: 'Hands & Fingers',
    parentLink: 'link_r_hand',
    childLink: 'part_r_fingers_assembly',
    axis: 'z',
    minAngle: deg(-10),
    maxAngle: deg(85),
    defaultAngle: deg(10),
    maxVelocity: 6.5,
    defaultMotorStrength: 14,
    defaultDamping: 1.0,
    mirrorPartnerId: 'j_l_fingers_curl',
    mirrorSign: -1,
  },
  {
    id: 'j_r_thumb_curl',
    label: 'R Thumb Curl',
    category: 'Hands & Fingers',
    parentLink: 'link_r_hand',
    childLink: 'part_r_thumb_assembly',
    axis: 'z',
    minAngle: deg(-15),
    maxAngle: deg(65),
    defaultAngle: deg(8),
    maxVelocity: 6.5,
    defaultMotorStrength: 12,
    defaultDamping: 1.0,
    mirrorPartnerId: 'j_l_thumb_curl',
    mirrorSign: -1,
  },
];

export const JOINT_MAP: Record<string, JointDefinition> = Object.fromEntries(
  JOINT_DEFINITIONS.map((j) => [j.id, j]),
);

export function createNeutralPose(): PoseMap {
  const pose: PoseMap = {};
  for (const joint of JOINT_DEFINITIONS) {
    pose[joint.id] = joint.defaultAngle;
  }
  return pose;
}

export function clampJointAngle(jointId: string, angle: number): number {
  const def = JOINT_MAP[jointId];
  if (!def) return angle;
  if (Number.isNaN(angle) || !Number.isFinite(angle)) return def.defaultAngle;
  return Math.max(def.minAngle, Math.min(def.maxAngle, angle));
}

/**
 * Conceptual PD actuator torque estimate:
 *   tau = clamp(Kp * (q_target - q_measured) - Kd * q_dot, -Kp, Kp)
 * Returns 0 when Emergency Stop disables joint drives.
 */
export function estimateJointPdTorqueNm(
  targetAngleRad: number,
  measuredAngleRad: number,
  velocityRadS: number,
  stiffnessNmPerRad: number,
  dampingNmSPerRad: number,
  emergencyStopped = false,
): number {
  if (emergencyStopped) return 0;
  const raw = stiffnessNmPerRad * (targetAngleRad - measuredAngleRad) - dampingNmSPerRad * velocityRadS;
  const limit = Math.max(1, stiffnessNmPerRad);
  return Math.max(-limit, Math.min(limit, raw));
}

export function clampPose(pose: PoseMap): PoseMap {
  const out: PoseMap = createNeutralPose();
  for (const joint of JOINT_DEFINITIONS) {
    const val = pose[joint.id];
    out[joint.id] = val !== undefined ? clampJointAngle(joint.id, val) : joint.defaultAngle;
  }
  return out;
}

export function mirrorPose(pose: PoseMap, sourceSide: 'l' | 'r' = 'l'): PoseMap {
  const out: PoseMap = { ...pose };
  for (const joint of JOINT_DEFINITIONS) {
    if (!joint.mirrorPartnerId) continue;
    const isSource =
      (sourceSide === 'l' && joint.id.startsWith('j_l_')) ||
      (sourceSide === 'r' && joint.id.startsWith('j_r_'));
    if (isSource) {
      const sign = joint.mirrorSign ?? 1;
      const val = pose[joint.id] ?? joint.defaultAngle;
      out[joint.mirrorPartnerId] = clampJointAngle(joint.mirrorPartnerId, val * sign);
    }
  }
  return out;
}

export function interpolatePose(a: PoseMap, b: PoseMap, t: number, smooth = true): PoseMap {
  const u = Math.max(0, Math.min(1, t));
  const alpha = smooth ? u * u * (3 - 2 * u) : u;
  const result: PoseMap = {};
  for (const joint of JOINT_DEFINITIONS) {
    const va = a[joint.id] ?? joint.defaultAngle;
    const vb = b[joint.id] ?? joint.defaultAngle;
    result[joint.id] = clampJointAngle(joint.id, va + (vb - va) * alpha);
  }
  return result;
}

export const BUILTIN_POSE_PRESETS: PosePreset[] = [
  {
    id: 'pose_neutral',
    name: 'Neutral / Ready',
    description: 'Balanced standing neutral posture with relaxed elbows.',
    angles: createNeutralPose(),
  },
  {
    id: 'pose_upright',
    name: 'Stand Upright',
    description: 'Zeroed upright calibration posture (0 deg across all links).',
    angles: Object.fromEntries(JOINT_DEFINITIONS.map((j) => [j.id, 0])),
  },
  {
    id: 'pose_raise_right_hand',
    name: 'Raise Right Hand',
    description: 'Right arm raised forward and overhead in greeting gesture.',
    angles: {
      ...createNeutralPose(),
      j_r_shoulder_pitch: deg(-125),
      j_r_shoulder_roll: deg(-18),
      j_r_elbow_pitch: deg(-40),
      j_r_fingers_curl: deg(5),
      j_neck_yaw: deg(-10),
    },
  },
  {
    id: 'pose_squat',
    name: 'Athletic Squat',
    description: 'Grounded hip, knee, and flat-foot ankle flexion lowering center of mass.',
    angles: {
      ...createNeutralPose(),
      j_waist_pitch: deg(20),
      j_l_hip_pitch: deg(-58),
      j_r_hip_pitch: deg(-58),
      j_l_knee_pitch: deg(96),
      j_r_knee_pitch: deg(96),
      j_l_ankle_pitch: deg(-38),
      j_r_ankle_pitch: deg(-38),
      j_l_shoulder_pitch: deg(-38),
      j_r_shoulder_pitch: deg(-38),
      j_l_elbow_pitch: deg(-45),
      j_r_elbow_pitch: deg(-45),
    },
  },
  {
    id: 'pose_reach_forward',
    name: 'Forward Reach',
    description: 'Right arm extended forward toward workspace bench.',
    angles: {
      ...createNeutralPose(),
      j_waist_yaw: deg(-12),
      j_waist_pitch: deg(10),
      j_r_shoulder_pitch: deg(-76),
      j_r_shoulder_roll: deg(-8),
      j_r_elbow_pitch: deg(-22),
      j_r_fingers_curl: deg(35),
      j_neck_pitch: deg(12),
    },
  },
  {
    id: 'pose_sit',
    name: 'Seated Inspection',
    description: '90-degree hip and knee flexion grounded on the inspection bench.',
    rootPosition: [0, -0.405, -0.24],
    angles: {
      ...createNeutralPose(),
      j_l_hip_pitch: deg(-88),
      j_r_hip_pitch: deg(-88),
      j_l_knee_pitch: deg(88),
      j_r_knee_pitch: deg(88),
      j_l_ankle_pitch: deg(0),
      j_r_ankle_pitch: deg(0),
      j_l_shoulder_pitch: deg(-24),
      j_r_shoulder_pitch: deg(-24),
      j_l_elbow_pitch: deg(-58),
      j_r_elbow_pitch: deg(-58),
    },
  },
];
