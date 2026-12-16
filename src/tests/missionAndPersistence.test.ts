import { describe, expect, it } from 'vitest';
import * as THREE from 'three';
import { createNeutralPose, deg } from '@/robotics/joints/jointConfig';
import {
  planMissionCommand,
  splitMissionCommands,
  validateStructuredLlmAction,
} from '@/robotics/mission/commandPipeline';
import {
  solveArmInverseKinematics,
  solveGroundedRootPose,
} from '@/robotics/kinematics/kinematics';
import {
  validateGraspProximity,
  validateWaypointCollisionFree,
  verifyObjectInContainer,
} from '@/robotics/manipulation/manipulationController';
import { computeSimulatedGroundTruthDetections } from '@/robotics/sensors/visionPerception';
import {
  createDefaultPlaygroundObjects,
  createDefaultProject,
  validateProjectJson,
} from '@/services/projectStorage';
import { formatTelemetryCsv } from '@/services/telemetryExport';
import { getLivePlaygroundObjects, liveObjectPositions } from '@/robotics/model/liveFrameState';

describe('Mission Control, Vision Projection, Project Schema & Telemetry CSV', () => {
  it('executes all supported natural-language robot commands deterministically', () => {
    const pose = createNeutralPose();
    const objs = createDefaultPlaygroundObjects();

    const supported = [
      'Raise your right hand',
      'Look left',
      'Wave',
      'Stand upright',
      'Reach toward the red cube',
      'Return to neutral position',
      'Stop',
      'Reset simulation',
    ];

    for (const cmd of supported) {
      const report = planMissionCommand(cmd, pose, objs);
      expect(report.status).toBe('executed');
      expect(report.validation.valid).toBe(true);
      expect(report.plan).not.toBeNull();
    }
  });

  it('rejects unsupported commands and unreachable targets cleanly without executing', () => {
    const pose = createNeutralPose();
    const objs = createDefaultPlaygroundObjects();

    const bad = planMissionCommand('Walk upstairs and brew coffee autonomously', pose, objs);
    expect(bad.status).toBe('unsupported');
    expect(bad.plan).toBeNull();

    const farReach = planMissionCommand('Reach to 5.0, 2.0, 4.0', pose, objs);
    expect(farReach.status).toBe('rejected');
    expect(farReach.validation.valid).toBe(false);
    expect(farReach.plan).toBeNull();
  });

  it('projects scene objects inside the head camera frustum and ignores objects behind camera', () => {
    const cam = new THREE.PerspectiveCamera(62, 16 / 10, 0.05, 25);
    cam.position.set(0, 1.64, 0.1);
    cam.lookAt(0, 0.8, 0.5);
    cam.updateMatrixWorld();

    const objs = createDefaultPlaygroundObjects();
    const detections = computeSimulatedGroundTruthDetections(cam, objs);
    expect(detections.some((d) => d.id === 'obj_red_cube')).toBe(true);

    const behindCam = new THREE.PerspectiveCamera(62, 16 / 10, 0.05, 25);
    behindCam.position.set(0, 1.64, 0.1);
    behindCam.lookAt(0, 1.64, -5);
    behindCam.updateMatrixWorld();

    const none = computeSimulatedGroundTruthDetections(behindCam, objs);
    expect(none.length).toBe(0);
  });

  it('validates exported project JSON schemas and rejects invalid schemas', () => {
    const proj = createDefaultProject();
    const json = JSON.parse(JSON.stringify(proj));
    const okRes = validateProjectJson(json);
    expect(okRes.ok).toBe(true);

    const badRes = validateProjectJson({ schemaVersion: 1, name: 'Broken' });
    expect(badRes.ok).toBe(false);
  });

  it('formats telemetry samples to CSV with N/A for unavailable IK error', () => {
    const csv = formatTelemetryCsv([
      {
        timestamp: 1000,
        simTime: 1.5,
        fps: 59.8,
        physicsHz: 60,
        comX: 0.001,
        comY: 0.94,
        comZ: 0.01,
        rightHandX: -0.22,
        rightHandY: 0.78,
        rightHandZ: 0.12,
        ikTargetErrorMeters: null,
        activeJointAngleDeg: -14.0,
        activeJointVelocityDeg: 0.0,
        activeJointTorqueEstNm: 1.25,
        bodyPitchDeg: 0.0,
        bodyRollDeg: 0.0,
        leftFootContact: true,
        rightFootContact: true,
        staticallyStable: true,
      },
    ]);
    const lines = csv.split('\n');
    expect(lines.length).toBe(2);
    expect(lines[1]).toContain('N/A');
    expect(lines[1]).toContain('59.8');
    expect(lines[1]).toContain('1.25');
  });

  it('tracks live moved object positions for vision and mission planning', () => {
    const objs = createDefaultPlaygroundObjects();
    liveObjectPositions['obj_red_cube'] = [-0.35, 0.05, 0.65];
    const resolved = getLivePlaygroundObjects(objs);
    const cube = resolved.find((o) => o.id === 'obj_red_cube');
    expect(cube?.position).toEqual([-0.35, 0.05, 0.65]);
    delete liveObjectPositions['obj_red_cube'];
  });

  it('plans pick-and-place, look_object, grounded sit/squat, and enforces structured LLM schema', () => {
    const pose = createNeutralPose();
    const objs = createDefaultPlaygroundObjects();

    const pickPlan = planMissionCommand(
      'Pick up the red cube and place it in the container',
      pose,
      objs,
    );
    expect(pickPlan.status).toBe('executed');
    expect(pickPlan.plan?.kind).toBe('pick_and_place');
    expect(pickPlan.plan?.targetObjectId).toBe('obj_red_cube');
    expect(pickPlan.plan?.destinationContainerId).toBe('obj_target_bin');

    const lookObj = planMissionCommand('Look at the red cube', pose, objs);
    expect(lookObj.status).toBe('executed');
    expect(lookObj.intent.intent).toBe('look_object');

    const sitOk = planMissionCommand('Sit on the bench', pose, objs);
    expect(sitOk.status).toBe('executed');

    const sitRejected = planMissionCommand(
      'Sit on the bench',
      pose,
      objs.filter((o) => o.type !== 'chair'),
    );
    expect(sitRejected.status).toBe('rejected');

    expect(splitMissionCommands('Look at the red cube; raise your right hand').length).toBe(2);
    expect(splitMissionCommands('Pick up the red cube and place it in the container').length).toBe(1);

    const bin = objs.find((o) => o.id === 'obj_target_bin')!;
    expect(verifyObjectInContainer(bin.position, bin).inside).toBe(true);
    expect(verifyObjectInContainer([-1.2, 0.7, 0.5], bin).inside).toBe(false);

    expect(validateGraspProximity([0, 0.7, 0.5], [0.02, 0.7, 0.5], deg(60), 'right').ok).toBe(true);
    expect(validateGraspProximity([0.5, 0.7, 0.5], [0.02, 0.7, 0.5], deg(60), 'right').ok).toBe(false);

    const llmOk = validateStructuredLlmAction({ kind: 'play_clip', label: 'Wave', clipId: 'clip_wave' });
    expect(llmOk.ok).toBe(true);
    const llmBad = validateStructuredLlmAction({ kind: 'eval_js', code: 'process.exit()' });
    expect(llmBad.ok).toBe(false);
  });

  it('converges wrist-aligned arm IK cleanly on default cube grasp and bin drop waypoints', () => {
    const objs = createDefaultPlaygroundObjects();
    const cube = objs.find((o) => o.id === 'obj_red_cube')!;
    const bin = objs.find((o) => o.id === 'obj_target_bin')!;
    const pose0 = createNeutralPose();
    const root = solveGroundedRootPose(pose0, objs).rootPosition;
    const graspPt: [number, number, number] = [cube.position[0], cube.position[1] + 0.03, cube.position[2]];
    const dropPt: [number, number, number] = [bin.position[0], bin.position[1] + 0.11, bin.position[2]];

    const ignore = new Set([cube.id, bin.id]);
    expect(validateWaypointCollisionFree(graspPt, objs, ignore).valid).toBe(true);
    expect(validateWaypointCollisionFree(dropPt, objs, ignore).valid).toBe(true);

    const graspIk = solveArmInverseKinematics({
      arm: 'right',
      target: graspPt,
      initialPose: pose0,
      rootPosition: root,
      includeWaist: true,
      wristAlignDown: true,
      damping: 0.045,
      stepSize: 0.8,
      maxIterations: 80,
      toleranceMeters: 0.015,
    });
    expect(graspIk.errorMeters).toBeLessThan(0.08);
    expect(validateGraspProximity(graspIk.finalPosition, cube.position, deg(68), 'right').ok).toBe(true);

    const dropIk = solveArmInverseKinematics({
      arm: 'right',
      target: dropPt,
      initialPose: graspIk.pose,
      rootPosition: root,
      includeWaist: true,
      wristAlignDown: true,
      damping: 0.045,
      stepSize: 0.8,
      maxIterations: 80,
      toleranceMeters: 0.015,
    });
    expect(dropIk.errorMeters).toBeLessThan(0.08);
  });
});
