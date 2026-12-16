import { describe, expect, it } from 'vitest';
import {
  BUILTIN_POSE_PRESETS,
  JOINT_DEFINITIONS,
  JOINT_MAP,
  clampJointAngle,
  clampPose,
  createNeutralPose,
  deg,
  interpolatePose,
  mirrorPose,
} from '@/robotics/joints/jointConfig';
import { BUILTIN_MOTION_CLIPS, evaluateMotionClip } from '@/robotics/motion/motionPresets';

describe('AURA MK-01 Joint Configuration & Motion Interpolation', () => {
  it('defines 35 joints (31 body + 4 hand DOFs) with valid parent/child hierarchy', () => {
    expect(JOINT_DEFINITIONS.length).toBe(35);
    const ids = new Set(JOINT_DEFINITIONS.map((j) => j.id));
    expect(ids.size).toBe(35);

    for (const j of JOINT_DEFINITIONS) {
      expect(j.minAngle).toBeLessThan(j.maxAngle);
      expect(j.defaultAngle).toBeGreaterThanOrEqual(j.minAngle);
      expect(j.defaultAngle).toBeLessThanOrEqual(j.maxAngle);
      expect(j.maxVelocity).toBeGreaterThan(0);
      expect(j.parentLink.length).toBeGreaterThan(0);
      expect(j.childLink.length).toBeGreaterThan(0);
    }
  });

  it('strictly clamps joint angles within hardware limits and handles NaN safely', () => {
    const knee = JOINT_MAP['j_l_knee_pitch']!;
    expect(clampJointAngle(knee.id, 99)).toBeCloseTo(knee.maxAngle);
    expect(clampJointAngle(knee.id, -99)).toBeCloseTo(knee.minAngle);
    expect(clampJointAngle(knee.id, Number.NaN)).toBeCloseTo(knee.defaultAngle);
  });

  it('mirrors left-side joint angles to right-side partners with proper signs', () => {
    const pose = createNeutralPose();
    pose['j_l_shoulder_pitch'] = deg(-90);
    pose['j_l_shoulder_roll'] = deg(45);
    pose['j_l_elbow_pitch'] = deg(-60);

    const mirrored = mirrorPose(pose, 'l');
    expect(mirrored['j_r_shoulder_pitch']).toBeCloseTo(deg(-90));
    expect(mirrored['j_r_shoulder_roll']).toBeCloseTo(deg(-45));
    expect(mirrored['j_r_elbow_pitch']).toBeCloseTo(deg(-60));
  });

  it('smoothly interpolates between poses while enforcing joint limits', () => {
    const a = createNeutralPose();
    const b = clampPose({ ...a, j_r_shoulder_pitch: deg(-120), j_neck_yaw: deg(40) });
    const mid = interpolatePose(a, b, 0.5, true);
    expect(mid['j_r_shoulder_pitch']).toBeCloseTo((a['j_r_shoulder_pitch']! + b['j_r_shoulder_pitch']!) * 0.5);
    expect(mid['j_neck_yaw']).toBeCloseTo(deg(20));
  });

  it('evaluates all 10 built-in motion clips without NaN and preserves JSON serialization', () => {
    expect(BUILTIN_MOTION_CLIPS.length).toBeGreaterThanOrEqual(10);
    for (const clip of BUILTIN_MOTION_CLIPS) {
      const roundTripped = JSON.parse(JSON.stringify(clip));
      const sampled = evaluateMotionClip(roundTripped, clip.duration * 0.5);
      for (const j of JOINT_DEFINITIONS) {
        const val = sampled[j.id]!;
        expect(Number.isFinite(val)).toBe(true);
        expect(val).toBeGreaterThanOrEqual(j.minAngle - 1e-6);
        expect(val).toBeLessThanOrEqual(j.maxAngle + 1e-6);
      }
    }
    expect(BUILTIN_POSE_PRESETS.length).toBeGreaterThanOrEqual(6);
  });
});
