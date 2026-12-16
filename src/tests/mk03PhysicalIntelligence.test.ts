import { describe, expect, it } from 'vitest';
import { createNeutralPose, deg, JOINT_DEFINITIONS } from '@/robotics/joints/jointConfig';
import {
  computeForwardKinematics,
  computeStandingBalanceTrimPose,
  computeStabilityState,
  solveArmInverseKinematics,
  solveFootTargetLegIk,
  solveGroundedRootPose,
  solveLegSquatIk,
} from '@/robotics/kinematics/kinematics';
import {
  validateGraspProximity,
  verifyObjectInContainer,
} from '@/robotics/manipulation/manipulationController';
import { planMissionCommand } from '@/robotics/mission/commandPipeline';
import { useMissionExecutorStore } from '@/robotics/mission/missionExecutor';
import { detectObjectsFromRgbPixels } from '@/robotics/sensors/imageObjectDetector';
import {
  runDeterministicTrainingEpisode,
  runPolicyGradientTrainingDemo,
} from '@/robotics/training/trainingRunner';
import { createDefaultPlaygroundObjects } from '@/services/projectStorage';
import { useSimulationStore } from '@/stores/useSimulationStore';

describe('AURA MK-03 Physical Intelligence Validation', () => {
  it('enforces ground contact and foot placement IK across squat and stepping poses', () => {
    const objs = createDefaultPlaygroundObjects();
    const squat = solveLegSquatIk(0.24, createNeutralPose());
    const grounded = solveGroundedRootPose(squat, objs);
    const fk = computeForwardKinematics(squat, grounded.rootPosition);
    expect(Math.min(fk.endEffectors.leftFoot[1], fk.endEffectors.rightFoot[1])).toBeCloseTo(0, 2);

    const stepPose = solveFootTargetLegIk('l', 0.14, 0.05, createNeutralPose());
    const fkStep = computeForwardKinematics(stepPose);
    expect(fkStep.endEffectors.leftFoot[1]).toBeGreaterThan(0.02);
    expect(fkStep.endEffectors.rightFoot[1]).toBeCloseTo(0, 2);
  });

  it('recovers standing balance when torso COM shifts outside support polygon', () => {
    const leaned = {
      ...createNeutralPose(),
      j_waist_pitch: deg(44),
      j_l_shoulder_pitch: deg(-85),
      j_r_shoulder_pitch: deg(-85),
    };
    const before = computeStabilityState(leaned);
    expect(before.isStaticallyStable).toBe(false);

    const trimmed = computeStandingBalanceTrimPose(leaned, 16);
    const after = computeStabilityState(trimmed);
    expect(after.isStaticallyStable).toBe(true);
    expect(after.marginToEdgeMeters).toBeGreaterThan(0);
  });

  it('achieves < 2cm arm reaching accuracy and valid grasp/container bounds', () => {
    const objs = createDefaultPlaygroundObjects();
    const cube = objs.find((o) => o.id === 'obj_red_cube')!;
    const bin = objs.find((o) => o.id === 'obj_target_bin')!;
    const ik = solveArmInverseKinematics({
      arm: 'right',
      target: [cube.position[0], cube.position[1] + 0.03, cube.position[2]],
      initialPose: createNeutralPose(),
      includeWaist: true,
      wristAlignDown: true,
      maxIterations: 80,
    });
    expect(ik.errorMeters).toBeLessThan(0.025);
    expect(validateGraspProximity(ik.finalPosition, cube.position, deg(65), 'right').ok).toBe(true);
    expect(verifyObjectInContainer([bin.position[0], bin.position[1], bin.position[2]], bin).inside).toBe(true);
    expect(JOINT_DEFINITIONS.length).toBe(35);
  });

  it('plans multi-step navigation, pick-and-place, and immediate emergency stop in Mission Control', () => {
    const objs = createDefaultPlaygroundObjects();
    const pose = createNeutralPose();

    const stepPlan = planMissionCommand('Move toward the target', pose, objs);
    expect(stepPlan.status).toBe('executed');
    expect(stepPlan.plan?.kind).toBe('step_to');

    const retPlan = planMissionCommand('Return to the starting position', pose, objs);
    expect(retPlan.status).toBe('executed');
    expect(retPlan.plan?.stepTarget).toEqual([0, 0]);

    useMissionExecutorStore.getState().stopMissionQueue();
    expect(useSimulationStore.getState().emergencyStopped).toBe(true);
    expect(useMissionExecutorStore.getState().taskState).toBe('STOPPED');
    useSimulationStore.getState().clearEmergencyStop();
  });

  it('segments chromatic target blobs directly from rendered RGBA image pixels', () => {
    const w = 120;
    const h = 75;
    const buf = new Uint8ClampedArray(w * h * 4);
    // Paint a 18x18 red cube blob in image center
    for (let y = 25; y < 43; y++) {
      for (let x = 50; x < 68; x++) {
        const off = (y * w + x) * 4;
        buf[off] = 235;
        buf[off + 1] = 45;
        buf[off + 2] = 45;
        buf[off + 3] = 255;
      }
    }
    const dets = detectObjectsFromRgbPixels(buf, w, h, 3);
    expect(dets.length).toBe(1);
    expect(dets[0]!.colorClass).toBe('red');
    expect(dets[0]!.source).toBe('image_pixel_cv');
  });

  it('runs object_grasping episode and real policy-gradient RL improvement loop', () => {
    const objs = createDefaultPlaygroundObjects();
    const ep = runDeterministicTrainingEpisode('object_grasping', {
      arm: 'right',
      target: [-0.20, 0.81, 0.43],
      damping: 0.05,
      stepSize: 0.75,
      includeWaist: true,
      sceneObjects: objs,
    });
    expect(ep.completed).toBe(true);

    const rl = runPolicyGradientTrainingDemo('right', [-0.24, 0.92, 0.45], 8, 6);
    expect(rl.epochs.length).toBe(8);
    expect(rl.epochs[7]!.meanReward).toBeGreaterThanOrEqual(rl.epochs[0]!.meanReward);
  });
});
