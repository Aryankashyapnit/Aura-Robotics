import { beforeEach, describe, expect, it } from 'vitest';
import { JOINT_DEFINITIONS, clampJointAngle, createNeutralPose } from '@/robotics/joints/jointConfig';
import { computeForwardKinematics } from '@/robotics/kinematics/kinematics';
import {
  buildWorldModelSnapshot,
  executeBenchmarkMission,
  planBenchmarkMission,
} from '@/robotics/brain/embodiedBrain';
import {
  resetLocomotionToOrigin,
  stepLocomotionFrame,
} from '@/robotics/kinematics/steppingController';
import {
  stepManipulationFrame,
  useManipulationStore,
} from '@/robotics/manipulation/manipulationController';
import { stepMissionQueueFrame, useMissionExecutorStore } from '@/robotics/mission/missionExecutor';
import {
  liveFrameState,
  liveGraspConstraint,
  liveObjectPositions,
} from '@/robotics/model/liveFrameState';
import { useRobotStore } from '@/stores/useRobotStore';
import { useSimulationStore } from '@/stores/useSimulationStore';

function stepAll(dt: number) {
  stepLocomotionFrame(dt);
  const targetAngles = useRobotStore.getState().targetAngles;
  for (const jDef of JOINT_DEFINITIONS) {
    const prev = liveFrameState.measuredAngles[jDef.id] ?? jDef.defaultAngle;
    const tgt = clampJointAngle(jDef.id, targetAngles[jDef.id] ?? jDef.defaultAngle);
    const maxDelta = jDef.maxVelocity * dt;
    const delta = Math.max(-maxDelta, Math.min(maxDelta, (tgt - prev) * Math.min(1, 14 * dt)));
    liveFrameState.measuredAngles[jDef.id] = clampJointAngle(jDef.id, prev + delta);
  }
  const loco = liveFrameState.locomotionPose;
  liveFrameState.rootPosition = [loco.x, 0, loco.z];
  const rq: [number, number, number, number] = [0, Math.sin(loco.yaw / 2), 0, Math.cos(loco.yaw / 2)];
  const fk = computeForwardKinematics(liveFrameState.measuredAngles, liveFrameState.rootPosition, rq);
  liveFrameState.endEffectors = fk.endEffectors;
  if (liveGraspConstraint.active && liveGraspConstraint.objectId) {
    const hand = liveGraspConstraint.arm === 'left' ? fk.endEffectors.leftHand : fk.endEffectors.rightHand;
    liveObjectPositions[liveGraspConstraint.objectId] = [
      hand[0] + liveGraspConstraint.localOffset[0],
      hand[1] + liveGraspConstraint.localOffset[1],
      hand[2] + liveGraspConstraint.localOffset[2],
    ];
  }
  stepManipulationFrame(dt);
  stepMissionQueueFrame(dt);
}

describe('MK-06 Embodied AI Brain & Benchmark Missions A/B/C', () => {
  beforeEach(() => {
    useSimulationStore.getState().clearEmergencyStop();
    useSimulationStore.getState().resetSimulation();
    useSimulationStore.getState().setPlaying(true);
    useRobotStore.getState().setPose(createNeutralPose());
    useManipulationStore.getState().cancelManipulation(false);
    resetLocomotionToOrigin();
    liveFrameState.measuredAngles = { ...createNeutralPose() };
    liveObjectPositions['obj_red_cube'] = [-0.20, 0.785, 0.43];
  });

  it('builds structured WorldModel and enforces Mission C skill preconditions', () => {
    const blockedWorld = buildWorldModelSnapshot('mission_c', false, true);
    expect(blockedWorld.detectedObjects.length).toBeGreaterThanOrEqual(2);
    expect(blockedWorld.obstacles.length).toBeGreaterThanOrEqual(1);
    const blockedPlan = planBenchmarkMission('mission_c', blockedWorld);
    expect(blockedPlan.ok).toBe(false);
    expect(blockedPlan.reason).toContain('requires validated locomotion');

    const readyWorld = buildWorldModelSnapshot('mission_c', true, true);
    const readyPlan = planBenchmarkMission('mission_c', readyWorld);
    expect(readyPlan.ok).toBe(true);
    expect(readyPlan.steps.length).toBe(4);
  });

  it('executes Benchmark Mission A and Mission B across independent trials', () => {
    for (const mission of ['mission_a', 'mission_b'] as const) {
      for (let t = 0; t < 3; t++) {
        useSimulationStore.getState().resetSimulation();
        useSimulationStore.getState().setPlaying(true);
        useManipulationStore.getState().cancelManipulation(false);
        resetLocomotionToOrigin();
        liveFrameState.measuredAngles = { ...createNeutralPose() };
        liveObjectPositions['obj_red_cube'] = [-0.20, 0.785, 0.43];

        useMissionExecutorStore.getState().clearQueue();
        const res = executeBenchmarkMission(mission, true, true);
        expect(res.ok).toBe(true);

        for (let step = 0; step < 900; step++) {
          stepAll(1 / 60);
          const st = useMissionExecutorStore.getState().taskState;
          if (st === 'SUCCEEDED' || st === 'FAILED' || st === 'STOPPED') break;
        }
        expect(useMissionExecutorStore.getState().taskState).toBe('SUCCEEDED');
      }
    }
  });
});
