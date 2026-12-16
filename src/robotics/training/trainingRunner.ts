import { createNeutralPose, deg } from '@/robotics/joints/jointConfig';
import {
  computeForwardKinematics,
  computeStabilityState,
  solveArmInverseKinematics,
} from '@/robotics/kinematics/kinematics';
import {
  validateGraspProximity,
  validateWaypointCollisionFree,
  verifyObjectInContainer,
} from '@/robotics/manipulation/manipulationController';
import type { PlaygroundObject, PoseMap } from '@/types/robotics';

export type TrainingTaskId =
  | 'standing_balance'
  | 'reach_target'
  | 'track_moving_target'
  | 'manipulate_object';

export interface EpisodeStepMetric {
  step: number;
  timeSec: number;
  errorMeters: number;
  reward: number;
}

export interface TrainingEpisodeResult {
  id: string;
  taskId: TrainingTaskId;
  taskLabel: string;
  completed: boolean;
  durationMs: number;
  finalErrorMeters: number;
  falls: number;
  collisions: number;
  totalReward: number;
  rewardHistory: EpisodeStepMetric[];
  finalPose: PoseMap;
}

export function runDeterministicTrainingEpisode(
  taskId: TrainingTaskId,
  options: {
    arm: 'left' | 'right';
    target: [number, number, number];
    damping: number;
    stepSize: number;
    includeWaist: boolean;
    sceneObjects: PlaygroundObject[];
  },
): TrainingEpisodeResult {
  const t0 = performance.now();
  const basePose = createNeutralPose();
  const side = options.arm === 'left' ? 'l' : 'r';

  if (taskId === 'standing_balance') {
    const steps = 40;
    const rewardHistory: EpisodeStepMetric[] = [];
    let pose: PoseMap = {
      ...basePose,
      j_waist_pitch: deg(12),
      j_l_ankle_pitch: deg(-4),
      j_r_ankle_pitch: deg(-4),
    };
    let falls = 0;
    let collisions = 0;
    let totalReward = 0;
    let finalMargin = 0;

    // Closed-loop posture balance recovery across 40 discrete 25 ms ticks
    const kp = Math.max(0.15, Math.min(0.65, options.stepSize * 0.45));
    const kd = Math.max(0.01, Math.min(0.3, options.damping));
    let pitchVel = 0;

    for (let s = 1; s <= steps; s++) {
      const pitch = pose['j_waist_pitch'] ?? 0;
      const accel = -kp * pitch * 12 - kd * pitchVel * 8;
      pitchVel += accel * 0.025;
      const nextPitch = pitch + pitchVel * 0.025;
      pose = {
        ...pose,
        j_waist_pitch: nextPitch,
        j_l_ankle_pitch: -nextPitch * 0.3,
        j_r_ankle_pitch: -nextPitch * 0.3,
      };
      const st = computeStabilityState(pose);
      finalMargin = Math.max(0, 0.06 - st.marginToEdgeMeters);
      if (!st.isStaticallyStable) {
        if (Math.abs(st.bodyOrientationDeg[0]) > 38) falls += 1;
      }
      if (st.comWorld[1] < 0.45) collisions += 1;

      const stepReward = (st.isStaticallyStable ? 1.0 : -0.5) - Math.abs(pitch) * 1.5;
      totalReward += stepReward;
      rewardHistory.push({
        step: s,
        timeSec: Number((s * 0.025).toFixed(3)),
        errorMeters: Number(Math.abs(st.comGroundProjection[1] - 0.025).toFixed(4)),
        reward: Number(stepReward.toFixed(3)),
      });
    }

    const stFinal = computeStabilityState(pose);
    return {
      id: `ep_${Date.now()}`,
      taskId,
      taskLabel: 'Maintain Standing Posture',
      completed: falls === 0 && stFinal.isStaticallyStable,
      durationMs: Math.max(0.1, performance.now() - t0),
      finalErrorMeters: finalMargin,
      falls,
      collisions,
      totalReward: Number(totalReward.toFixed(2)),
      rewardHistory,
      finalPose: pose,
    };
  }

  if (taskId === 'track_moving_target') {
    const steps = 32;
    let pose = { ...basePose };
    const rewardHistory: EpisodeStepMetric[] = [];
    let totalReward = 0;
    let collisions = 0;
    let lastErr = 0;

    for (let s = 1; s <= steps; s++) {
      const theta = (s / steps) * Math.PI * 2;
      const dynTarget: [number, number, number] = [
        options.target[0] + Math.sin(theta) * 0.12,
        Math.max(0.75, options.target[1] + Math.cos(theta) * 0.08),
        options.target[2],
      ];
      const col = validateWaypointCollisionFree(dynTarget, options.sceneObjects, new Set());
      if (!col.valid) collisions += 1;

      const res = solveArmInverseKinematics({
        arm: options.arm,
        target: dynTarget,
        initialPose: pose,
        damping: options.damping,
        stepSize: options.stepSize,
        maxIterations: 18,
        includeWaist: options.includeWaist,
      });
      pose = res.pose;
      lastErr = res.errorMeters;
      const rew = Math.max(-2, -lastErr * 4 + (lastErr < 0.025 ? 0.5 : 0));
      totalReward += rew;
      rewardHistory.push({
        step: s,
        timeSec: Number((s * 0.05).toFixed(2)),
        errorMeters: Number(lastErr.toFixed(4)),
        reward: Number(rew.toFixed(3)),
      });
    }

    return {
      id: `ep_${Date.now()}`,
      taskId,
      taskLabel: 'Track Moving Target',
      completed: lastErr <= 0.035 && collisions === 0,
      durationMs: Math.max(0.1, performance.now() - t0),
      finalErrorMeters: lastErr,
      falls: 0,
      collisions,
      totalReward: Number(totalReward.toFixed(2)),
      rewardHistory,
      finalPose: pose,
    };
  }

  if (taskId === 'manipulate_object') {
    const cube = options.sceneObjects.find((o) => o.id === 'obj_red_cube') ??
      options.sceneObjects.find((o) => !o.isStatic && o.type === 'cube');
    const bin = options.sceneObjects.find((o) => o.type === 'container');
    const objPos: [number, number, number] = cube ? [...cube.position] : [-0.22, 0.705, 0.50];
    const binPos: [number, number, number] = bin ? [...bin.position] : [0.12, 0.705, 0.50];

    const stages: { label: string; wp: [number, number, number]; grip: boolean }[] = [
      { label: 'Pre-Grasp', wp: [objPos[0], objPos[1] + 0.14, objPos[2]], grip: false },
      { label: 'Approach', wp: [objPos[0], objPos[1] + 0.03, objPos[2]], grip: true },
      { label: 'Lift', wp: [objPos[0], objPos[1] + 0.21, objPos[2]], grip: true },
      { label: 'Transfer', wp: [binPos[0], binPos[1] + 0.23, binPos[2]], grip: true },
      { label: 'Place', wp: [binPos[0], binPos[1] + 0.10, binPos[2]], grip: false },
    ];

    let pose = { ...basePose };
    const rewardHistory: EpisodeStepMetric[] = [];
    let collisions = 0;
    let totalReward = 0;
    let finalErr = 0;
    let graspOk = true;
    const ignore = new Set([cube?.id ?? '', bin?.id ?? '']);

    stages.forEach((stg, idx) => {
      const cCheck = validateWaypointCollisionFree(stg.wp, options.sceneObjects, ignore);
      if (!cCheck.valid) collisions += 1;
      const res = solveArmInverseKinematics({
        arm: options.arm,
        target: stg.wp,
        initialPose: pose,
        includeWaist: true,
        wristAlignDown: true,
        damping: options.damping,
        stepSize: options.stepSize,
        maxIterations: 75,
      });
      pose = {
        ...res.pose,
        [`j_${side}_fingers_curl`]: stg.grip ? deg(side === 'r' ? 68 : -68) : 0,
      };
      finalErr = res.errorMeters;
      if (stg.label === 'Approach') {
        const g = validateGraspProximity(res.finalPosition, objPos, pose[`j_${side}_fingers_curl`] ?? 0, options.arm);
        graspOk = g.ok;
      }
      const stepRew = (res.converged ? 1.0 : -0.5) - res.errorMeters * 5;
      totalReward += stepRew;
      rewardHistory.push({
        step: idx + 1,
        timeSec: Number(((idx + 1) * 0.7).toFixed(2)),
        errorMeters: Number(res.errorMeters.toFixed(4)),
        reward: Number(stepRew.toFixed(3)),
      });
    });

    const fkEnd = computeForwardKinematics(pose);
    const eeFinal = options.arm === 'left' ? fkEnd.endEffectors.leftHand : fkEnd.endEffectors.rightHand;
    const binPlaced = bin ? verifyObjectInContainer([eeFinal[0], bin.position[1], eeFinal[2]], bin).inside : false;

    return {
      id: `ep_${Date.now()}`,
      taskId,
      taskLabel: 'Manipulate Object (Pick & Place)',
      completed: graspOk && binPlaced && collisions === 0,
      durationMs: Math.max(0.1, performance.now() - t0),
      finalErrorMeters: finalErr,
      falls: 0,
      collisions,
      totalReward: Number(totalReward.toFixed(2)),
      rewardHistory,
      finalPose: pose,
    };
  }

  // Default: reach_target incremental trajectory
  const steps = 20;
  let pose = { ...basePose };
  const rewardHistory: EpisodeStepMetric[] = [];
  let totalReward = 0;
  let collisions = 0;
  let lastErr = 1;

  for (let s = 1; s <= steps; s++) {
    const res = solveArmInverseKinematics({
      arm: options.arm,
      target: options.target,
      initialPose: pose,
      damping: options.damping,
      stepSize: options.stepSize,
      maxIterations: 3,
      includeWaist: options.includeWaist,
    });
    pose = res.pose;
    lastErr = res.errorMeters;
    const check = validateWaypointCollisionFree(res.finalPosition, options.sceneObjects, new Set());
    if (!check.valid) collisions += 1;

    const rew = Math.max(-2, -lastErr * 4 + (lastErr <= 0.015 ? 0.5 : 0));
    totalReward += rew;
    rewardHistory.push({
      step: s,
      timeSec: Number((s * 0.05).toFixed(2)),
      errorMeters: Number(lastErr.toFixed(4)),
      reward: Number(rew.toFixed(3)),
    });
  }

  return {
    id: `ep_${Date.now()}`,
    taskId,
    taskLabel: 'Reach Static Target',
    completed: lastErr <= 0.02 && collisions === 0,
    durationMs: Math.max(0.1, performance.now() - t0),
    finalErrorMeters: lastErr,
    falls: 0,
    collisions,
    totalReward: Number(totalReward.toFixed(2)),
    rewardHistory,
    finalPose: pose,
  };
}

export function buildFrontendIsaacLabConfigJson(taskId: TrainingTaskId, target: [number, number, number]): string {
  return JSON.stringify(
    {
      schema: 'aura.isaac_lab_task_cfg.v1',
      robot: 'AURA MK-02',
      taskId,
      mjcfPath: 'backend/simulation/aura_mk02.xml',
      actionDim: 35,
      targetPosition: target,
      note: 'Exported interface configuration for external NVIDIA Isaac Lab / Gymnasium PPO training.',
    },
    null,
    2,
  );
}
