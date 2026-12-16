import type { Keyframe, MotionClip, PoseMap } from '@/types/robotics';
import {
  JOINT_DEFINITIONS,
  createNeutralPose,
  deg,
  interpolatePose,
} from '@/robotics/joints/jointConfig';

const neutral = createNeutralPose();
const zeroUpright: PoseMap = Object.fromEntries(JOINT_DEFINITIONS.map((j) => [j.id, 0]));

function kf(id: string, time: number, overrides: PoseMap, easing: 'linear' | 'smooth' = 'smooth'): Keyframe {
  return {
    id,
    time,
    angles: { ...neutral, ...overrides },
    easing,
  };
}

/**
 * Sample a MotionClip at arbitrary playback time `t` (seconds).
 */
export function evaluateMotionClip(clip: MotionClip, timeSec: number): PoseMap {
  if (clip.keyframes.length === 0) return { ...neutral };
  const sorted = [...clip.keyframes].sort((a, b) => a.time - b.time);
  const duration = Math.max(0.001, clip.duration);
  const t = clip.loop ? ((timeSec % duration) + duration) % duration : Math.max(0, Math.min(duration, timeSec));

  if (t <= sorted[0]!.time) return { ...sorted[0]!.angles };
  const last = sorted[sorted.length - 1]!;
  if (t >= last.time) return { ...last.angles };

  for (let i = 0; i < sorted.length - 1; i++) {
    const a = sorted[i]!;
    const b = sorted[i + 1]!;
    if (t >= a.time && t <= b.time) {
      const span = Math.max(1e-5, b.time - a.time);
      const u = (t - a.time) / span;
      return interpolatePose(a.angles, b.angles, u, b.easing === 'smooth');
    }
  }
  return { ...last.angles };
}

export const BUILTIN_MOTION_CLIPS: MotionClip[] = [
  {
    id: 'clip_idle',
    name: 'Idle',
    description: 'Subtle standby respiratory/sensor scan cycle (keyframed kinematic clip).',
    duration: 4.0,
    loop: true,
    isKeyframedAnimation: true,
    keyframes: [
      kf('idle_0', 0.0, { j_neck_yaw: deg(0), j_neck_pitch: deg(2), j_waist_pitch: deg(1) }),
      kf('idle_1', 1.2, { j_neck_yaw: deg(14), j_neck_pitch: deg(-2), j_waist_pitch: deg(2), j_r_elbow_pitch: deg(-18) }),
      kf('idle_2', 2.8, { j_neck_yaw: deg(-14), j_neck_pitch: deg(3), j_waist_pitch: deg(0), j_l_elbow_pitch: deg(-18) }),
      kf('idle_3', 4.0, { j_neck_yaw: deg(0), j_neck_pitch: deg(2), j_waist_pitch: deg(1) }),
    ],
  },
  {
    id: 'clip_stand_upright',
    name: 'Stand Upright',
    description: 'Transition from neutral stance to exact 0-degree calibration posture.',
    duration: 1.5,
    loop: false,
    isKeyframedAnimation: true,
    keyframes: [
      { id: 'stand_0', time: 0.0, angles: { ...neutral }, easing: 'smooth' },
      { id: 'stand_1', time: 1.5, angles: { ...zeroUpright }, easing: 'smooth' },
    ],
  },
  {
    id: 'clip_wave',
    name: 'Wave',
    description: 'Right-arm friendly greeting wave sequence with head orientation.',
    duration: 3.4,
    loop: false,
    isKeyframedAnimation: true,
    keyframes: [
      kf('wave_0', 0.0, {}),
      kf('wave_1', 0.8, {
        j_neck_yaw: deg(-12),
        j_r_shoulder_pitch: deg(-92),
        j_r_shoulder_roll: deg(-28),
        j_r_elbow_pitch: deg(-86),
        j_r_forearm_roll: deg(20),
        j_r_fingers_curl: deg(6),
      }),
      kf('wave_2', 1.35, {
        j_neck_yaw: deg(-12),
        j_r_shoulder_pitch: deg(-92),
        j_r_shoulder_roll: deg(-45),
        j_r_elbow_pitch: deg(-64),
        j_r_wrist_roll: deg(-22),
        j_r_fingers_curl: deg(6),
      }),
      kf('wave_3', 1.9, {
        j_neck_yaw: deg(-12),
        j_r_shoulder_pitch: deg(-92),
        j_r_shoulder_roll: deg(-22),
        j_r_elbow_pitch: deg(-94),
        j_r_wrist_roll: deg(22),
        j_r_fingers_curl: deg(6),
      }),
      kf('wave_4', 2.45, {
        j_neck_yaw: deg(-12),
        j_r_shoulder_pitch: deg(-92),
        j_r_shoulder_roll: deg(-42),
        j_r_elbow_pitch: deg(-66),
        j_r_wrist_roll: deg(-18),
        j_r_fingers_curl: deg(6),
      }),
      kf('wave_5', 3.4, {}),
    ],
  },
  {
    id: 'clip_head_rotation',
    name: 'Head Rotation',
    description: 'Full pan-tilt optical sensor calibration sweep.',
    duration: 3.6,
    loop: false,
    isKeyframedAnimation: true,
    keyframes: [
      kf('head_0', 0.0, {}),
      kf('head_1', 0.9, { j_neck_yaw: deg(58), j_neck_pitch: deg(-8) }),
      kf('head_2', 1.8, { j_neck_yaw: deg(-58), j_neck_pitch: deg(12) }),
      kf('head_3', 2.7, { j_neck_yaw: deg(0), j_neck_pitch: deg(-20) }),
      kf('head_4', 3.6, {}),
    ],
  },
  {
    id: 'clip_arm_extension',
    name: 'Arm Extension',
    description: 'Symmetric bilateral shoulder and elbow range-of-motion check.',
    duration: 3.2,
    loop: false,
    isKeyframedAnimation: true,
    keyframes: [
      kf('arm_0', 0.0, {}),
      kf('arm_1', 1.1, {
        j_l_shoulder_pitch: deg(-88),
        j_r_shoulder_pitch: deg(-88),
        j_l_shoulder_roll: deg(18),
        j_r_shoulder_roll: deg(-18),
        j_l_elbow_pitch: deg(0),
        j_r_elbow_pitch: deg(0),
      }),
      kf('arm_2', 2.1, {
        j_l_shoulder_pitch: deg(-15),
        j_r_shoulder_pitch: deg(-15),
        j_l_shoulder_roll: deg(86),
        j_r_shoulder_roll: deg(-86),
        j_l_elbow_pitch: deg(-5),
        j_r_elbow_pitch: deg(-5),
      }),
      kf('arm_3', 3.2, {}),
    ],
  },
  {
    id: 'clip_squat',
    name: 'Squat',
    description: 'Synchronized hip, knee, and ankle flexion cycle (keyframed).',
    duration: 3.0,
    loop: false,
    isKeyframedAnimation: true,
    keyframes: [
      kf('sq_0', 0.0, {}),
      kf('sq_1', 1.3, {
        j_waist_pitch: deg(20),
        j_l_hip_pitch: deg(-58),
        j_r_hip_pitch: deg(-58),
        j_l_knee_pitch: deg(96),
        j_r_knee_pitch: deg(96),
        j_l_ankle_pitch: deg(-38),
        j_r_ankle_pitch: deg(-38),
        j_l_shoulder_pitch: deg(-40),
        j_r_shoulder_pitch: deg(-40),
        j_l_elbow_pitch: deg(-42),
        j_r_elbow_pitch: deg(-42),
      }),
      kf('sq_2', 1.8, {
        j_waist_pitch: deg(20),
        j_l_hip_pitch: deg(-58),
        j_r_hip_pitch: deg(-58),
        j_l_knee_pitch: deg(96),
        j_r_knee_pitch: deg(96),
        j_l_ankle_pitch: deg(-38),
        j_r_ankle_pitch: deg(-38),
        j_l_shoulder_pitch: deg(-40),
        j_r_shoulder_pitch: deg(-40),
        j_l_elbow_pitch: deg(-42),
        j_r_elbow_pitch: deg(-42),
      }),
      kf('sq_3', 3.0, {}),
    ],
  },
  {
    id: 'clip_sit',
    name: 'Sit',
    description: 'Lower-body 90-degree bench seating transition.',
    duration: 2.2,
    loop: false,
    isKeyframedAnimation: true,
    keyframes: [
      kf('sit_0', 0.0, {}),
      kf('sit_1', 2.2, {
        j_l_hip_pitch: deg(-88),
        j_r_hip_pitch: deg(-88),
        j_l_knee_pitch: deg(88),
        j_r_knee_pitch: deg(88),
        j_l_ankle_pitch: deg(0),
        j_r_ankle_pitch: deg(0),
        j_l_shoulder_pitch: deg(-22),
        j_r_shoulder_pitch: deg(-22),
        j_l_elbow_pitch: deg(-58),
        j_r_elbow_pitch: deg(-58),
      }),
    ],
  },
  {
    id: 'clip_reach',
    name: 'Reach',
    description: 'Right-hand reach toward forward tabletop zone.',
    duration: 2.4,
    loop: false,
    isKeyframedAnimation: true,
    keyframes: [
      kf('reach_0', 0.0, {}),
      kf('reach_1', 1.2, {
        j_waist_yaw: deg(-14),
        j_waist_pitch: deg(14),
        j_neck_yaw: deg(-12),
        j_neck_pitch: deg(16),
        j_r_shoulder_pitch: deg(-78),
        j_r_shoulder_roll: deg(-8),
        j_r_elbow_pitch: deg(-20),
        j_r_fingers_curl: deg(15),
      }),
      kf('reach_2', 2.4, {
        j_waist_yaw: deg(-14),
        j_waist_pitch: deg(14),
        j_neck_yaw: deg(-12),
        j_neck_pitch: deg(16),
        j_r_shoulder_pitch: deg(-78),
        j_r_shoulder_roll: deg(-8),
        j_r_elbow_pitch: deg(-20),
        j_r_fingers_curl: deg(55),
        j_r_thumb_curl: deg(38),
      }),
    ],
  },
  {
    id: 'clip_walking_preview',
    name: 'Walking Preview (Keyframed)',
    description:
      'Kinematic gait cycle preview ONLY — keyframed leg/arm swing demonstration, NOT autonomous dynamic bipedal locomotion.',
    duration: 2.0,
    loop: true,
    isKeyframedAnimation: true,
    keyframes: [
      kf(
        'walk_0',
        0.0,
        {
          j_l_hip_pitch: deg(-22),
          j_l_knee_pitch: deg(14),
          j_l_ankle_pitch: deg(8),
          j_r_hip_pitch: deg(18),
          j_r_knee_pitch: deg(24),
          j_r_ankle_pitch: deg(-22),
          j_l_shoulder_pitch: deg(16),
          j_r_shoulder_pitch: deg(-22),
          j_waist_yaw: deg(-6),
        },
        'linear',
      ),
      kf(
        'walk_1',
        0.5,
        {
          j_l_hip_pitch: deg(0),
          j_l_knee_pitch: deg(8),
          j_r_hip_pitch: deg(-12),
          j_r_knee_pitch: deg(48),
          j_l_shoulder_pitch: deg(0),
          j_r_shoulder_pitch: deg(0),
          j_waist_yaw: deg(0),
        },
        'linear',
      ),
      kf(
        'walk_2',
        1.0,
        {
          j_l_hip_pitch: deg(18),
          j_l_knee_pitch: deg(24),
          j_l_ankle_pitch: deg(-22),
          j_r_hip_pitch: deg(-22),
          j_r_knee_pitch: deg(14),
          j_r_ankle_pitch: deg(8),
          j_l_shoulder_pitch: deg(-22),
          j_r_shoulder_pitch: deg(16),
          j_waist_yaw: deg(6),
        },
        'linear',
      ),
      kf(
        'walk_3',
        1.5,
        {
          j_l_hip_pitch: deg(-12),
          j_l_knee_pitch: deg(48),
          j_r_hip_pitch: deg(0),
          j_r_knee_pitch: deg(8),
          j_l_shoulder_pitch: deg(0),
          j_r_shoulder_pitch: deg(0),
          j_waist_yaw: deg(0),
        },
        'linear',
      ),
      kf(
        'walk_4',
        2.0,
        {
          j_l_hip_pitch: deg(-22),
          j_l_knee_pitch: deg(14),
          j_l_ankle_pitch: deg(8),
          j_r_hip_pitch: deg(18),
          j_r_knee_pitch: deg(24),
          j_r_ankle_pitch: deg(-22),
          j_l_shoulder_pitch: deg(16),
          j_r_shoulder_pitch: deg(-22),
          j_waist_yaw: deg(-6),
        },
        'linear',
      ),
    ],
  },
  {
    id: 'clip_pick_and_place',
    name: 'Pick-and-Place Demo',
    description: 'Keyframed pick, grasp, lateral transfer, and release demonstration.',
    duration: 4.8,
    loop: false,
    isKeyframedAnimation: true,
    keyframes: [
      kf('pp_0', 0.0, {}),
      kf('pp_1', 1.0, {
        j_waist_yaw: deg(-18),
        j_waist_pitch: deg(15),
        j_neck_yaw: deg(-15),
        j_neck_pitch: deg(18),
        j_r_shoulder_pitch: deg(-74),
        j_r_elbow_pitch: deg(-24),
        j_r_fingers_curl: deg(0),
      }),
      kf('pp_2', 1.8, {
        j_waist_yaw: deg(-18),
        j_waist_pitch: deg(15),
        j_neck_yaw: deg(-15),
        j_neck_pitch: deg(18),
        j_r_shoulder_pitch: deg(-74),
        j_r_elbow_pitch: deg(-24),
        j_r_fingers_curl: deg(62),
        j_r_thumb_curl: deg(44),
      }),
      kf('pp_3', 3.0, {
        j_waist_yaw: deg(20),
        j_waist_pitch: deg(10),
        j_neck_yaw: deg(16),
        j_neck_pitch: deg(14),
        j_r_shoulder_pitch: deg(-64),
        j_r_shoulder_roll: deg(-18),
        j_r_elbow_pitch: deg(-46),
        j_r_fingers_curl: deg(62),
        j_r_thumb_curl: deg(44),
      }),
      kf('pp_4', 3.8, {
        j_waist_yaw: deg(20),
        j_waist_pitch: deg(10),
        j_neck_yaw: deg(16),
        j_neck_pitch: deg(14),
        j_r_shoulder_pitch: deg(-64),
        j_r_shoulder_roll: deg(-18),
        j_r_elbow_pitch: deg(-46),
        j_r_fingers_curl: deg(4),
        j_r_thumb_curl: deg(4),
      }),
      kf('pp_5', 4.8, {}),
    ],
  },
];
