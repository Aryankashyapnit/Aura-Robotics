import * as THREE from 'three';
import { create } from 'zustand';
import { JOINT_MAP, clampJointAngle, createNeutralPose, deg } from '@/robotics/joints/jointConfig';
import {
  computeForwardKinematics,
  solveArmInverseKinematics,
  worldToRobotLocal,
} from '@/robotics/kinematics/kinematics';
import {
  getLivePlaygroundObjects,
  liveFrameState,
  liveGraspConstraint,
  liveObjectPositions,
} from '@/robotics/model/liveFrameState';
import { useRobotStore } from '@/stores/useRobotStore';
import { useSimulationStore } from '@/stores/useSimulationStore';
import { useTelemetryStore } from '@/stores/useTelemetryStore';
import type { PlaygroundObject, PoseMap } from '@/types/robotics';

export type ManipulationPhase =
  | 'idle'
  | 'identifying'
  | 'pre_grasp'
  | 'approach'
  | 'closing_gripper'
  | 'lifting'
  | 'transferring'
  | 'lowering'
  | 'releasing'
  | 'verifying'
  | 'retracting'
  | 'succeeded'
  | 'failed'
  | 'stopped';

export interface ManipulationState {
  phase: ManipulationPhase;
  arm: 'left' | 'right';
  targetObjectId: string | null;
  destinationContainerId: string | null;
  progressPct: number;
  currentAction: string;
  failureReason: string | null;
  verifiedInsideContainer: boolean;
  lastErrorMeters: number;
  phaseElapsedSec: number;
  waypoints: {
    preGrasp: [number, number, number];
    grasp: [number, number, number];
    lift: [number, number, number];
    aboveBin: [number, number, number];
    dropInsideBin: [number, number, number];
  } | null;

  startPickAndPlace: (targetObjectId?: string, containerId?: string, arm?: 'left' | 'right') => boolean;
  cancelManipulation: (stoppedByEmergency?: boolean) => void;
  setManipulationPatch: (patch: Partial<ManipulationState>) => void;
}

const PHASE_PROGRESS: Record<ManipulationPhase, number> = {
  idle: 0,
  identifying: 6,
  pre_grasp: 18,
  approach: 32,
  closing_gripper: 46,
  lifting: 60,
  transferring: 74,
  lowering: 84,
  releasing: 90,
  verifying: 95,
  retracting: 98,
  succeeded: 100,
  failed: 0,
  stopped: 0,
};

export function validateGraspProximity(
  handPosition: [number, number, number],
  objectPosition: [number, number, number],
  fingerCurlRad: number,
  arm: 'left' | 'right',
): { ok: boolean; distanceMeters: number; reason?: string } {
  const dist = Math.hypot(
    handPosition[0] - objectPosition[0],
    handPosition[1] - objectPosition[1],
    handPosition[2] - objectPosition[2],
  );
  const absCurl = arm === 'right' ? fingerCurlRad : -fingerCurlRad;
  if (dist > 0.145) {
    return {
      ok: false,
      distanceMeters: dist,
      reason: `Grasp missed: hand-to-object distance ${(dist * 100).toFixed(1)} cm > 14.5 cm threshold.`,
    };
  }
  if (absCurl < deg(40)) {
    return {
      ok: false,
      distanceMeters: dist,
      reason: `Gripper did not achieve closure threshold (curl ${(absCurl * 180 / Math.PI).toFixed(0)} deg < 40 deg).`,
    };
  }
  return { ok: true, distanceMeters: dist };
}

export function verifyObjectInContainer(
  objectPos: [number, number, number],
  containerObj: PlaygroundObject,
): { inside: boolean; offsetMeters: number } {
  const [bx, by, bz] = containerObj.position;
  const [w, h, d] = containerObj.scale;
  const dx = Math.abs(objectPos[0] - bx);
  const dz = Math.abs(objectPos[2] - bz);
  const offsetMeters = Math.hypot(dx, dz);
  const insideX = dx <= w * 0.48;
  const insideZ = dz <= d * 0.48;
  const insideY = objectPos[1] >= by - h * 0.55 && objectPos[1] <= by + h * 1.1;
  return { inside: insideX && insideZ && insideY, offsetMeters };
}

export function validateWaypointCollisionFree(
  point: [number, number, number],
  sceneObjects: PlaygroundObject[],
  ignoreIds: Set<string>,
): { valid: boolean; reason?: string } {
  if (point[1] < 0.08) {
    return { valid: false, reason: `Waypoint Y=${point[1].toFixed(2)} m penetrates floor zone.` };
  }
  for (const obj of sceneObjects) {
    if (ignoreIds.has(obj.id)) continue;
    if (obj.type === 'table') {
      const topY = obj.position[1] + obj.scale[1] * 0.5;
      const inX = Math.abs(point[0] - obj.position[0]) <= obj.scale[0] * 0.5;
      const inZ = Math.abs(point[2] - obj.position[2]) <= obj.scale[2] * 0.5;
      if (inX && inZ && point[1] < topY + 0.025) {
        return {
          valid: false,
          reason: `Waypoint [${point.map((v) => v.toFixed(2)).join(', ')}] collides with "${obj.name}" tabletop (${topY.toFixed(2)} m).`,
        };
      }
    }
  }
  return { valid: true };
}

function solveAlignedReachPose(
  arm: 'left' | 'right',
  target: [number, number, number],
  basePose: PoseMap,
  gripClosed: boolean,
  headLookAt: [number, number, number],
): { pose: PoseMap; errorMeters: number; converged: boolean } {
  const loco = liveFrameState.locomotionPose;
  const res = solveArmInverseKinematics({
    arm,
    target,
    initialPose: basePose,
    rootPosition: liveFrameState.rootPosition,
    rootYaw: loco.yaw,
    includeWaist: true,
    wristAlignDown: true,
    damping: 0.045,
    stepSize: 0.8,
    maxIterations: 80,
    toleranceMeters: 0.015,
  });

  const side = arm === 'left' ? 'l' : 'r';
  const curlSign = side === 'r' ? 1 : -1;
  const fingerCurl = gripClosed ? deg(68 * curlSign) : deg(4 * curlSign);
  const thumbCurl = gripClosed ? deg(50 * curlSign) : deg(4 * curlSign);

  const localLook = worldToRobotLocal(headLookAt, loco);
  const dx = localLook[0];
  const dy = localLook[1] - 1.64;
  const dz = Math.max(0.15, localLook[2] - 0.1);
  const neckYaw = clampJointAngle('j_neck_yaw', Math.atan2(dx, dz));
  const neckPitch = clampJointAngle('j_neck_pitch', THREE.MathUtils.clamp(-Math.atan2(dy, dz) * 0.65, -0.35, 0.55));

  return {
    pose: {
      ...res.pose,
      [`j_${side}_fingers_curl`]: clampJointAngle(`j_${side}_fingers_curl`, fingerCurl),
      [`j_${side}_thumb_curl`]: clampJointAngle(`j_${side}_thumb_curl`, thumbCurl),
      j_neck_yaw: neckYaw,
      j_neck_pitch: neckPitch,
    },
    errorMeters: res.errorMeters,
    converged: res.converged,
  };
}

let modulePhaseElapsedSec = 0;

export const useManipulationStore = create<ManipulationState>((set) => ({
  phase: 'idle',
  arm: 'right',
  targetObjectId: 'obj_red_cube',
  destinationContainerId: 'obj_target_bin',
  progressPct: 0,
  currentAction: 'Idle — ready for manipulation command',
  failureReason: null,
  verifiedInsideContainer: false,
  lastErrorMeters: 0,
  phaseElapsedSec: 0,
  waypoints: null,

  setManipulationPatch: (patch) => set((s) => ({ ...s, ...patch })),

  cancelManipulation: (stoppedByEmergency = false) => {
    modulePhaseElapsedSec = 0;
    liveGraspConstraint.active = false;
    liveGraspConstraint.objectId = null;
    set({
      phase: stoppedByEmergency ? 'stopped' : 'idle',
      progressPct: 0,
      phaseElapsedSec: 0,
      currentAction: stoppedByEmergency ? 'Stopped by Emergency Stop' : 'Cancelled',
      failureReason: stoppedByEmergency ? 'Emergency stop triggered during manipulation.' : null,
      waypoints: null,
    });
  },

  startPickAndPlace: (
    targetObjectId = 'obj_red_cube',
    containerId = 'obj_target_bin',
    preferredArm,
  ) => {
    const sim = useSimulationStore.getState();
    if (sim.emergencyStopped) {
      set({
        phase: 'failed',
        failureReason: 'Emergency stop is active. Release E-Stop before commanding manipulation.',
        currentAction: 'Blocked by E-Stop',
      });
      return false;
    }

    if (sim.simulationMode !== 'kinematic') {
      sim.setSimulationMode('kinematic');
    }
    sim.setClipPlaying(false);
    sim.setPlaying(true);

    const liveObjects = getLivePlaygroundObjects(sim.playgroundObjects);
    const obj = liveObjects.find((o) => o.id === targetObjectId) ?? liveObjects.find((o) => !o.isStatic && o.type === 'cube');
    const bin = liveObjects.find((o) => o.id === containerId) ?? liveObjects.find((o) => o.type === 'container');

    if (!obj) {
      set({
        phase: 'failed',
        failureReason: `Target object "${targetObjectId}" not found in workspace.`,
        currentAction: 'Object identification failed',
        verifiedInsideContainer: false,
      });
      return false;
    }
    if (!bin) {
      set({
        phase: 'failed',
        failureReason: `Destination container "${containerId}" not found in workspace.`,
        currentAction: 'Container lookup failed',
        verifiedInsideContainer: false,
      });
      return false;
    }

    const loco = liveFrameState.locomotionPose;
    const localObj = worldToRobotLocal(obj.position, loco);
    const arm: 'left' | 'right' = preferredArm ?? (localObj[0] > 0.14 ? 'left' : 'right');
    const shoulderX = arm === 'left' ? 0.225 : -0.225;
    const distFromShoulder = Math.hypot(localObj[0] - shoulderX, localObj[1] - 1.4, localObj[2]);
    if (distFromShoulder > 1.05) {
      set({
        phase: 'failed',
        failureReason: `Target "${obj.name}" is out of arm reach (${distFromShoulder.toFixed(2)} m > 1.05 m). Navigate closer to the workbench first.`,
        currentAction: 'Target out of reach',
        verifiedInsideContainer: false,
      });
      useTelemetryStore
        .getState()
        .logEvent('warn', 'MANIPULATION', `Pick-and-place rejected: "${obj.name}" is ${distFromShoulder.toFixed(2)} m from shoulder.`);
      return false;
    }
    const objPos: [number, number, number] = [...obj.position];
    const binPos: [number, number, number] = [...bin.position];

    // Collision-checked tabletop waypoints
    const preGrasp: [number, number, number] = [objPos[0], objPos[1] + 0.14, Math.max(0.32, objPos[2] - 0.03)];
    const grasp: [number, number, number] = [objPos[0], objPos[1] + 0.03, objPos[2]];
    const lift: [number, number, number] = [objPos[0], objPos[1] + 0.21, Math.max(0.32, objPos[2] - 0.02)];
    const aboveBin: [number, number, number] = [binPos[0], binPos[1] + 0.23, binPos[2]];
    const dropInsideBin: [number, number, number] = [binPos[0], binPos[1] + 0.10, binPos[2]];

    const ignore = new Set([obj.id, bin.id]);
    for (const wp of [preGrasp, grasp, lift, aboveBin, dropInsideBin]) {
      const check = validateWaypointCollisionFree(wp, liveObjects, ignore);
      if (!check.valid) {
        set({
          phase: 'failed',
          failureReason: check.reason ?? 'Waypoint collided with workspace fixture.',
          currentAction: 'Collision validation failed',
          verifiedInsideContainer: false,
        });
        return false;
      }
    }

    liveGraspConstraint.active = false;
    liveGraspConstraint.objectId = null;
    liveGraspConstraint.arm = arm;
    modulePhaseElapsedSec = 0;

    const ik = solveAlignedReachPose(arm, preGrasp, useRobotStore.getState().targetAngles, false, objPos);
    useRobotStore.getState().setPose(ik.pose);

    set({
      phase: 'pre_grasp',
      arm,
      targetObjectId: obj.id,
      destinationContainerId: bin.id,
      progressPct: PHASE_PROGRESS.pre_grasp,
      currentAction: `Reaching pre-grasp pose above ${obj.name}`,
      failureReason: null,
      verifiedInsideContainer: false,
      lastErrorMeters: ik.errorMeters,
      phaseElapsedSec: 0,
      waypoints: { preGrasp, grasp, lift, aboveBin, dropInsideBin },
    });

    useTelemetryStore
      .getState()
      .logEvent('info', 'MANIPULATION', `Started pick-and-place: "${obj.name}" -> "${bin.name}" (${arm} arm).`);
    return true;
  },
}));

/**
 * Advances the active pick-and-place task state machine inside the 3D render loop.
 * Coordinates IK waypoints, gripper closure proximity validation, physics grasp lock, and container verification.
 */
export function stepManipulationFrame(dt: number): void {
  const st = useManipulationStore.getState();
  if (
    st.phase === 'idle' ||
    st.phase === 'succeeded' ||
    st.phase === 'failed' ||
    st.phase === 'stopped' ||
    !st.waypoints
  ) {
    return;
  }

  const sim = useSimulationStore.getState();
  if (sim.emergencyStopped) {
    st.cancelManipulation(true);
    return;
  }
  if (!sim.isPlaying) return;

  const elapsed = modulePhaseElapsedSec + dt * sim.physicsConfig.simSpeed;
  modulePhaseElapsedSec = elapsed;
  const side = st.arm === 'left' ? 'l' : 'r';
  const handEe =
    st.arm === 'left' ? liveFrameState.endEffectors.leftHand : liveFrameState.endEffectors.rightHand;
  const liveObjs = getLivePlaygroundObjects(sim.playgroundObjects);
  const obj = liveObjs.find((o) => o.id === st.targetObjectId);
  const bin = liveObjs.find((o) => o.id === st.destinationContainerId);

  if (!obj || !bin) {
    liveGraspConstraint.active = false;
    liveGraspConstraint.objectId = null;
    modulePhaseElapsedSec = 0;
    st.setManipulationPatch({
      phase: 'failed',
      failureReason: 'Target object or container removed mid-task.',
      currentAction: 'Scene integrity check failed',
      progressPct: 0,
    });
    return;
  }

  const transition = (
    nextPhase: ManipulationPhase,
    action: string,
    poseTarget?: [number, number, number],
    closed = false,
    lookTarget?: [number, number, number],
  ) => {
    modulePhaseElapsedSec = 0;
    let err = st.lastErrorMeters;
    if (poseTarget) {
      const solved = solveAlignedReachPose(
        st.arm,
        poseTarget,
        useRobotStore.getState().targetAngles,
        closed,
        lookTarget ?? poseTarget,
      );
      useRobotStore.getState().setPose(solved.pose);
      err = solved.errorMeters;
    }
    st.setManipulationPatch({
      phase: nextPhase,
      phaseElapsedSec: 0,
      progressPct: PHASE_PROGRESS[nextPhase],
      currentAction: action,
      lastErrorMeters: err,
    });
  };

  if (st.phase === 'pre_grasp') {
    const dist = Math.hypot(
      handEe[0] - st.waypoints.preGrasp[0],
      handEe[1] - st.waypoints.preGrasp[1],
      handEe[2] - st.waypoints.preGrasp[2],
    );
    if ((dist < 0.06 && elapsed >= 0.45) || elapsed >= 1.1) {
      const liveGrasp: [number, number, number] = [obj.position[0], obj.position[1] + 0.03, obj.position[2]];
      transition('approach', `Descending to grasp ${obj.name}`, liveGrasp, false, obj.position);
      return;
    }
  } else if (st.phase === 'approach') {
    const dist = Math.hypot(
      handEe[0] - obj.position[0],
      handEe[1] - (obj.position[1] + 0.03),
      handEe[2] - obj.position[2],
    );
    if ((dist < 0.06 && elapsed >= 0.4) || elapsed >= 1.05) {
      modulePhaseElapsedSec = 0;
      const curPose = { ...useRobotStore.getState().targetAngles };
      const curlSign = side === 'r' ? 1 : -1;
      curPose[`j_${side}_fingers_curl`] = clampJointAngle(`j_${side}_fingers_curl`, deg(68 * curlSign));
      curPose[`j_${side}_thumb_curl`] = clampJointAngle(`j_${side}_thumb_curl`, deg(52 * curlSign));
      useRobotStore.getState().setPose(curPose);
      st.setManipulationPatch({
        phase: 'closing_gripper',
        phaseElapsedSec: 0,
        progressPct: PHASE_PROGRESS.closing_gripper,
        currentAction: `Closing ${st.arm} gripper fingers around ${obj.name}`,
      });
      return;
    }
  } else if (st.phase === 'closing_gripper') {
    const measuredCurl = liveFrameState.measuredAngles[`j_${side}_fingers_curl`] ?? 0;
    const absCurl = st.arm === 'right' ? measuredCurl : -measuredCurl;
    if ((elapsed >= 0.45 && absCurl >= deg(42)) || elapsed >= 0.9) {
      const check = validateGraspProximity(handEe, obj.position, measuredCurl, st.arm);
      if (!check.ok) {
        modulePhaseElapsedSec = 0;
        st.setManipulationPatch({
          phase: 'failed',
          phaseElapsedSec: 0,
          failureReason: check.reason ?? 'Grasp validation failed.',
          currentAction: 'Grasp failed',
          progressPct: 0,
        });
        useTelemetryStore.getState().logEvent('error', 'MANIPULATION', check.reason ?? 'Grasp failed.');
        return;
      }
      liveGraspConstraint.active = true;
      liveGraspConstraint.objectId = obj.id;
      liveGraspConstraint.arm = st.arm;
      liveGraspConstraint.localOffset = [0, -0.015, 0.01];
      transition('lifting', `Grasp established (${(check.distanceMeters * 100).toFixed(1)} cm) — lifting payload`, st.waypoints.lift, true, st.waypoints.lift);
      return;
    }
  } else if (st.phase === 'lifting') {
    const carriedPos = liveObjectPositions[obj.id] ?? obj.position;
    const carryDrift = Math.hypot(
      carriedPos[0] - handEe[0],
      carriedPos[1] - handEe[1],
      carriedPos[2] - handEe[2],
    );
    if (elapsed > 0.2 && carryDrift > 0.20) {
      liveGraspConstraint.active = false;
      liveGraspConstraint.objectId = null;
      modulePhaseElapsedSec = 0;
      st.setManipulationPatch({
        phase: 'failed',
        phaseElapsedSec: 0,
        progressPct: 0,
        failureReason: `Grasp slip detected during lift (offset ${(carryDrift * 100).toFixed(1)} cm > 20.0 cm).`,
        currentAction: 'Grasp slip detected',
      });
      return;
    }
    if (elapsed >= 0.7) {
      transition('transferring', `Transferring ${obj.name} over ${bin.name}`, st.waypoints.aboveBin, true, bin.position);
      return;
    }
  } else if (st.phase === 'transferring') {
    const dist = Math.hypot(
      handEe[0] - st.waypoints.aboveBin[0],
      handEe[1] - st.waypoints.aboveBin[1],
      handEe[2] - st.waypoints.aboveBin[2],
    );
    if ((dist < 0.08 && elapsed >= 0.6) || elapsed >= 1.2) {
      transition('lowering', `Lowering ${obj.name} into ${bin.name}`, st.waypoints.dropInsideBin, true, bin.position);
      return;
    }
  } else if (st.phase === 'lowering') {
    if (elapsed >= 0.65) {
      // Release gripper & disengage physical grasp constraint so Rapier gravity drops object into bin
      modulePhaseElapsedSec = 0;
      const curPose = { ...useRobotStore.getState().targetAngles };
      const curlSign = side === 'r' ? 1 : -1;
      curPose[`j_${side}_fingers_curl`] = clampJointAngle(`j_${side}_fingers_curl`, deg(4 * curlSign));
      curPose[`j_${side}_thumb_curl`] = clampJointAngle(`j_${side}_thumb_curl`, deg(4 * curlSign));
      useRobotStore.getState().setPose(curPose);
      liveGraspConstraint.active = false;
      liveGraspConstraint.objectId = null;
      st.setManipulationPatch({
        phase: 'releasing',
        phaseElapsedSec: 0,
        progressPct: PHASE_PROGRESS.releasing,
        currentAction: `Opening fingers & dropping ${obj.name} into ${bin.name}`,
      });
      return;
    }
  } else if (st.phase === 'releasing') {
    if (elapsed >= 0.55) {
      transition('verifying', `Verifying final position inside ${bin.name}`, st.waypoints.aboveBin, false, bin.position);
      return;
    }
  } else if (st.phase === 'verifying') {
    if (elapsed >= 0.55) {
      modulePhaseElapsedSec = 0;
      const actualPos = liveObjectPositions[obj.id] ?? obj.position;
      const verified = verifyObjectInContainer(actualPos, bin);
      useRobotStore.getState().setPose(createNeutralPose());
      if (verified.inside) {
        st.setManipulationPatch({
          phase: 'succeeded',
          phaseElapsedSec: 0,
          progressPct: 100,
          verifiedInsideContainer: true,
          currentAction: `Verified: "${obj.name}" inside "${bin.name}" (center offset ${(verified.offsetMeters * 100).toFixed(1)} cm)`,
          failureReason: null,
        });
        useTelemetryStore
          .getState()
          .logEvent(
            'success',
            'MANIPULATION',
            `Pick-and-place verified: "${obj.name}" placed inside "${bin.name}" at [${actualPos.map((v) => v.toFixed(2)).join(', ')}].`,
          );
      } else {
        st.setManipulationPatch({
          phase: 'failed',
          phaseElapsedSec: 0,
          progressPct: 0,
          verifiedInsideContainer: false,
          currentAction: 'Container placement verification failed',
          failureReason: `Object landed at [${actualPos.map((v) => v.toFixed(2)).join(', ')}], outside "${bin.name}" inner bounds.`,
        });
        useTelemetryStore.getState().logEvent('error', 'MANIPULATION', `Placement check failed for ${obj.name}.`);
      }
      return;
    }
  }
}

export function getJointDefaultOrMeasured(jointId: string): number {
  return liveFrameState.measuredAngles[jointId] ?? JOINT_MAP[jointId]?.defaultAngle ?? 0;
}

export function previewArmReachError(arm: 'left' | 'right', target: [number, number, number]): number {
  const yaw = liveFrameState.locomotionPose.yaw;
  const q: [number, number, number, number] = [0, Math.sin(yaw / 2), 0, Math.cos(yaw / 2)];
  const fk = computeForwardKinematics(liveFrameState.measuredAngles, liveFrameState.rootPosition, q);
  const ee = arm === 'left' ? fk.endEffectors.leftHand : fk.endEffectors.rightHand;
  return Math.hypot(ee[0] - target[0], ee[1] - target[1], ee[2] - target[2]);
}
