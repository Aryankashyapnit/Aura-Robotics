import type * as THREE from 'three';
import type { DetectedSceneObject, PoseMap, StabilityState } from '@/types/robotics';
import { createNeutralPose } from '@/robotics/joints/jointConfig';
import { computeForwardKinematics, computeStabilityState } from '@/robotics/kinematics/kinematics';

// Shared dynamic body world transforms written by DynamicPhysicsRobot when simulationMode === 'dynamic'
export const dynamicLinkMatrices: Record<string, THREE.Matrix4> = {};

// Shared live playground object world positions updated by Rapier bodies so Vision & Mission tracking stays accurate
export const liveObjectPositions: Record<string, [number, number, number]> = {};

export function getLivePlaygroundObjects<T extends { id: string; position: [number, number, number] }>(
  objects: T[],
): T[] {
  return objects.map((obj) => {
    const livePos = liveObjectPositions[obj.id];
    return livePos ? { ...obj, position: livePos } : obj;
  });
}

// Shared vision lab callback so Vision Lab module receives live offscreen RGB/Depth frames
let visionFrameConsumer: ((canvas: HTMLCanvasElement) => void) | null = null;
export function registerVisionFrameConsumer(cb: ((canvas: HTMLCanvasElement) => void) | null) {
  visionFrameConsumer = cb;
}
export function emitVisionFrame(canvas: HTMLCanvasElement) {
  if (visionFrameConsumer) visionFrameConsumer(canvas);
}

/**
 * High-frequency mutable state updated inside the 3D simulation loop (useFrame)
 * and sampled at ~10 Hz by UI telemetry/inspector widgets to avoid React re-render overhead on every frame.
 */
export interface LiveFrameState {
  measuredAngles: PoseMap;
  jointVelocities: PoseMap;
  endEffectors: {
    headCamera: [number, number, number];
    headForward: [number, number, number];
    leftHand: [number, number, number];
    rightHand: [number, number, number];
    leftFoot: [number, number, number];
    rightFoot: [number, number, number];
  };
  stability: StabilityState;
  fps: number;
  physicsHz: number;
  rapierStepCount: number;
  headDetections: DetectedSceneObject[];
  lastCapturedFrameDataUrl: string | null;
}

const initialPose = createNeutralPose();
const initialFk = computeForwardKinematics(initialPose);
const initialStability = computeStabilityState(initialPose);

export const liveFrameState: LiveFrameState = {
  measuredAngles: { ...initialPose },
  jointVelocities: Object.fromEntries(Object.keys(initialPose).map((k) => [k, 0])),
  endEffectors: initialFk.endEffectors,
  stability: initialStability,
  fps: 0,
  physicsHz: 0,
  rapierStepCount: 0,
  headDetections: [],
  lastCapturedFrameDataUrl: null,
};
