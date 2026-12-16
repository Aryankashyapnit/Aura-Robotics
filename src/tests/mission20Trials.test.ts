import { describe, expect, it } from 'vitest';
import { JOINT_DEFINITIONS, clampJointAngle, createNeutralPose } from '@/robotics/joints/jointConfig';
import { computeForwardKinematics } from '@/robotics/kinematics/kinematics';
import {
  resetLocomotionToOrigin,
  stepLocomotionFrame,
  useSteppingStore,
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

function syncSimulatedKinematicsAndCarry(dt: number) {
  const targetAngles = useRobotStore.getState().targetAngles;
  for (const jDef of JOINT_DEFINITIONS) {
    const prev = liveFrameState.measuredAngles[jDef.id] ?? jDef.defaultAngle;
    const tgt = clampJointAngle(jDef.id, targetAngles[jDef.id] ?? jDef.defaultAngle);
    const maxDelta = jDef.maxVelocity * dt;
    const delta = Math.max(-maxDelta, Math.min(maxDelta, (tgt - prev) * Math.min(1, 14 * dt)));
    const nextVal = clampJointAngle(jDef.id, prev + delta);
    liveFrameState.measuredAngles[jDef.id] = nextVal;
    // Verify zero invalid NaN or out-of-limit joints
    if (!Number.isFinite(nextVal) || nextVal < jDef.minAngle - 1e-5 || nextVal > jDef.maxAngle + 1e-5) {
      throw new Error(`Invalid joint state for ${jDef.id}: ${nextVal}`);
    }
  }

  const loco = liveFrameState.locomotionPose;
  liveFrameState.rootPosition = [loco.x, 0, loco.z];
  const rq: [number, number, number, number] = [0, Math.sin(loco.yaw / 2), 0, Math.cos(loco.yaw / 2)];
  const fk = computeForwardKinematics(liveFrameState.measuredAngles, liveFrameState.rootPosition, rq);
  liveFrameState.endEffectors = fk.endEffectors;

  if (liveGraspConstraint.active && liveGraspConstraint.objectId) {
    const hand =
      liveGraspConstraint.arm === 'left' ? fk.endEffectors.leftHand : fk.endEffectors.rightHand;
    liveObjectPositions[liveGraspConstraint.objectId] = [
      hand[0] + liveGraspConstraint.localOffset[0],
      hand[1] + liveGraspConstraint.localOffset[1],
      hand[2] + liveGraspConstraint.localOffset[2],
    ];
  }
}

describe('MK-04 20-Trial Autonomous Mission & Safety Validation', () => {
  it('completes the full 8-stage autonomous pick-place-return mission across 20 trials', () => {
    let successes = 0;
    let failures = 0;
    const durationsSec: number[] = [];
    const placementErrorsCm: number[] = [];

    for (let trial = 0; trial < 20; trial++) {
      // Reset simulation & place robot at slightly varied starting positions/yaws
      useSimulationStore.getState().clearEmergencyStop();
      useSimulationStore.getState().resetSimulation();
      useSimulationStore.getState().setPlaying(true);
      useRobotStore.getState().setPose(createNeutralPose());
      useManipulationStore.getState().cancelManipulation(false);
      resetLocomotionToOrigin();
      liveFrameState.measuredAngles = { ...createNeutralPose() };

      // Slight perturbation in starting pose across trials (home or slightly offset)
      const startX = trial % 4 === 0 ? 0 : ((trial % 5) - 2) * 0.12;
      const startZ = trial % 4 === 0 ? 0 : -0.15;
      const startYaw = trial % 3 === 0 ? 0 : 0.35;
      useSteppingStore.setState({ currentX: startX, currentZ: startZ, currentYaw: startYaw });
      liveFrameState.locomotionPose = { x: startX, z: startZ, yaw: startYaw };
      liveObjectPositions['obj_red_cube'] = [-0.20, 0.785, 0.43];

      const exec = useMissionExecutorStore.getState();
      exec.clearQueue();
      exec.submitCommand('Run autonomous mission');

      const dt = 1 / 60;
      let simClock = 0;
      const maxTimeSec = 25;

      while (simClock < maxTimeSec) {
        stepLocomotionFrame(dt);
        syncSimulatedKinematicsAndCarry(dt);
        stepManipulationFrame(dt);
        stepMissionQueueFrame(dt);
        simClock += dt;

        const st = useMissionExecutorStore.getState().taskState;
        if (st === 'SUCCEEDED' || st === 'FAILED' || st === 'STOPPED') {
          break;
        }
      }

      const finalMission = useMissionExecutorStore.getState();
      const finalStepping = useSteppingStore.getState();
      const finalManip = useManipulationStore.getState();
      const cubePos = liveObjectPositions['obj_red_cube']!;
      const binPos: [number, number, number] = [0.08, 0.785, 0.43];
      const errCm = Math.hypot(cubePos[0] - binPos[0], cubePos[2] - binPos[2]) * 100;

      if (
        finalMission.taskState === 'SUCCEEDED' &&
        finalManip.verifiedInsideContainer &&
        Math.hypot(finalStepping.currentX, finalStepping.currentZ) < 0.06 &&
        Math.abs(finalStepping.currentYaw) < 0.08
      ) {
        successes++;
        durationsSec.push(Number(simClock.toFixed(2)));
        placementErrorsCm.push(Number(errCm.toFixed(2)));
      } else {
        failures++;
      }
    }

    const avgDur = durationsSec.reduce((a, b) => a + b, 0) / Math.max(1, durationsSec.length);
    const avgErrCm = placementErrorsCm.reduce((a, b) => a + b, 0) / Math.max(1, placementErrorsCm.length);
    console.info(
      `[MK-04 20-TRIAL VALIDATION] successes=${successes}/20, failures=${failures}, avgDuration=${avgDur.toFixed(2)}s, avgPlacementErr=${avgErrCm.toFixed(2)}cm`,
    );

    expect(successes).toBe(20);
    expect(failures).toBe(0);
    expect(avgErrCm).toBeLessThan(5.0);
  });

  it('halts autonomous mission cleanly on emergency stop mid-execution', () => {
    useSimulationStore.getState().clearEmergencyStop();
    useSimulationStore.getState().resetSimulation();
    useSimulationStore.getState().setPlaying(true);
    resetLocomotionToOrigin();
    liveFrameState.measuredAngles = { ...createNeutralPose() };

    const exec = useMissionExecutorStore.getState();
    exec.clearQueue();
    exec.submitCommand('Run autonomous mission');

    for (let i = 0; i < 30; i++) {
      stepLocomotionFrame(1 / 60);
      syncSimulatedKinematicsAndCarry(1 / 60);
      stepManipulationFrame(1 / 60);
      stepMissionQueueFrame(1 / 60);
    }

    exec.stopMissionQueue();
    expect(useSimulationStore.getState().emergencyStopped).toBe(true);
    expect(useMissionExecutorStore.getState().taskState).toBe('STOPPED');
    expect(useSteppingStore.getState().phase).toBe('stopped');
  });
});
