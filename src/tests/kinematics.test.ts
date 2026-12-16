import { describe, expect, it } from 'vitest';
import {
  BUILTIN_POSE_PRESETS,
  createNeutralPose,
  deg,
  estimateJointPdTorqueNm,
  JOINT_DEFINITIONS,
  JOINT_MAP,
} from '@/robotics/joints/jointConfig';
import {
  computeForwardKinematics,
  computeStabilityFromLinks,
  computeStabilityState,
  solveArmInverseKinematics,
  solveFootTargetLegIk,
  solveGroundedRootPose,
  solveLegSquatIk,
} from '@/robotics/kinematics/kinematics';
import { createDefaultPlaygroundObjects } from '@/services/projectStorage';

describe('Forward Kinematics, Inverse Kinematics & Static Stability', () => {
  it('computes symmetric neutral end-effectors and ground-level feet via FK', () => {
    const zeroPose = Object.fromEntries(JOINT_DEFINITIONS.map((j) => [j.id, 0]));
    const fk = computeForwardKinematics(zeroPose);

    expect(fk.endEffectors.leftFoot[1]).toBeCloseTo(0, 2);
    expect(fk.endEffectors.rightFoot[1]).toBeCloseTo(0, 2);
    expect(fk.endEffectors.leftHand[0]).toBeCloseTo(0.225, 2);
    expect(fk.endEffectors.rightHand[0]).toBeCloseTo(-0.225, 2);
    expect(fk.endEffectors.headCamera[1]).toBeCloseTo(1.64, 2);
  });

  it('converges 3D arm IK solver onto reachable targets within joint limits', () => {
    const neutral = createNeutralPose();
    const target: [number, number, number] = [-0.24, 1.05, 0.42];
    const result = solveArmInverseKinematics({
      arm: 'right',
      target,
      initialPose: neutral,
      damping: 0.05,
      maxIterations: 80,
      toleranceMeters: 0.015,
    });

    expect(result.converged).toBe(true);
    expect(result.errorMeters).toBeLessThan(0.015);

    for (const j of JOINT_DEFINITIONS) {
      const ang = result.pose[j.id]!;
      expect(ang).toBeGreaterThanOrEqual(j.minAngle - 1e-6);
      expect(ang).toBeLessThanOrEqual(j.maxAngle + 1e-6);
    }
  });

  it('maintains joint limits even when IK target is outside workspace reach', () => {
    const neutral = createNeutralPose();
    const res = solveArmInverseKinematics({
      arm: 'left',
      target: [2.5, 2.5, 2.5],
      initialPose: neutral,
      maxIterations: 40,
    });
    expect(res.converged).toBe(false);
    for (const [id, angle] of Object.entries(res.pose)) {
      const def = JOINT_MAP[id]!;
      expect(angle).toBeGreaterThanOrEqual(def.minAngle - 1e-6);
      expect(angle).toBeLessThanOrEqual(def.maxAngle + 1e-6);
    }
  });

  it('reports static stability inside support polygon upright and unstable when pitched far forward', () => {
    const upright = createNeutralPose();
    const stOk = computeStabilityState(upright);
    expect(stOk.leftFootContact).toBe(true);
    expect(stOk.rightFootContact).toBe(true);
    expect(stOk.isStaticallyStable).toBe(true);
    expect(stOk.marginToEdgeMeters).toBeGreaterThan(0);

    const pitched = {
      ...upright,
      j_waist_pitch: deg(45),
      j_l_shoulder_pitch: deg(-90),
      j_r_shoulder_pitch: deg(-90),
      j_l_elbow_pitch: deg(0),
      j_r_elbow_pitch: deg(0),
    };
    const stUnstable = computeStabilityState(pitched);
    expect(stUnstable.comWorld[2]).toBeGreaterThan(0.135);
    expect(stUnstable.isStaticallyStable).toBe(false);
  });

  it('recomputes support polygon dynamically from lifted foot transforms and estimates PD torque accurately', () => {
    const pose = createNeutralPose();
    const fk = computeForwardKinematics(pose);
    const singleSupport = computeStabilityFromLinks(fk.linkTransforms, {
      left: true,
      right: false,
    });
    expect(singleSupport.leftFootContact).toBe(true);
    expect(singleSupport.rightFootContact).toBe(false);
    expect(singleSupport.contactPoints.find((c) => c.foot === 'left')?.normalForceN).toBeCloseTo(65 * 9.81, 1);
    expect(singleSupport.contactPoints.find((c) => c.foot === 'right')?.normalForceN).toBe(0);

    expect(estimateJointPdTorqueNm(1.0, 0.5, 0.2, 100, 10, false)).toBeCloseTo(48, 4);
    expect(estimateJointPdTorqueNm(1.0, 0.5, 0.2, 100, 10, true)).toBe(0);
  });

  it('pins feet at ground Y=0 during Squat & Leg IK and seats pelvis on bench during Sit', () => {
    const objs = createDefaultPlaygroundObjects();
    const squatPreset = BUILTIN_POSE_PRESETS.find((p) => p.id === 'pose_squat')!;
    const groundedSquat = solveGroundedRootPose(squatPreset.angles, objs);
    expect(groundedSquat.rootPosition[1]).toBeLessThan(-0.2);

    const fkSquat = computeForwardKinematics(squatPreset.angles, groundedSquat.rootPosition);
    expect(fkSquat.endEffectors.leftFoot[1]).toBeCloseTo(0, 2);
    expect(fkSquat.endEffectors.rightFoot[1]).toBeCloseTo(0, 2);
    const stSquat = computeStabilityState(squatPreset.angles, groundedSquat.rootPosition);
    expect(stSquat.leftFootContact).toBe(true);
    expect(stSquat.rightFootContact).toBe(true);
    expect(stSquat.isStaticallyStable).toBe(true);

    // Analytic Leg Squat IK keeps soles planted and joint angles clamped
    const ikSquatPose = solveLegSquatIk(0.28, createNeutralPose());
    const ikRoot = solveGroundedRootPose(ikSquatPose, objs);
    const fkIkSquat = computeForwardKinematics(ikSquatPose, ikRoot.rootPosition);
    expect(fkIkSquat.endEffectors.leftFoot[1]).toBeCloseTo(0, 2);
    const footTargetPose = solveFootTargetLegIk('l', 0.14, 0.18, createNeutralPose());
    expect(footTargetPose['j_l_knee_pitch']).toBeGreaterThan(0);

    // Sit rests cleanly on inspection bench when present and flags unsupported when absent
    const sitPreset = BUILTIN_POSE_PRESETS.find((p) => p.id === 'pose_sit')!;
    const seatedWithBench = solveGroundedRootPose(sitPreset.angles, objs);
    expect(seatedWithBench.seatedOnBench).toBe(true);
    expect(seatedWithBench.unsupportedSit).toBe(false);
    const fkSit = computeForwardKinematics(sitPreset.angles, seatedWithBench.rootPosition);
    expect(fkSit.endEffectors.leftFoot[1]).toBeCloseTo(0, 2);

    const noChair = objs.filter((o) => o.type !== 'chair');
    const seatedNoBench = solveGroundedRootPose(sitPreset.angles, noChair);
    expect(seatedNoBench.seatedOnBench).toBe(false);
    expect(seatedNoBench.unsupportedSit).toBe(true);
  });
});
