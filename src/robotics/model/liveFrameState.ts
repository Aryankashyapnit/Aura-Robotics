import type * as THREE from 'three';
import type { DetectedSceneObject, PoseMap, StabilityState } from '@/types/robotics';
import type { ImagePixelDetection } from '@/robotics/sensors/imageObjectDetector';
import { createNeutralPose } from '@/robotics/joints/jointConfig';
import { computeForwardKinematics, computeStabilityState } from '@/robotics/kinematics/kinematics';

// Shared dynamic body world transforms written by DynamicPhysicsRobot when simulationMode === 'dynamic'
export const dynamicLinkMatrices: Record<string, THREE.Matrix4> = {};

// Shared live playground object world positions & rotations updated by Rapier bodies
export const liveObjectPositions: Record<string, [number, number, number]> = {};
export const liveObjectQuaternions: Record<string, [number, number, number, number]> = {};

export interface GraspConstraintState {
  active: boolean;
  objectId: string | null;
  arm: 'left' | 'right';
  localOffset: [number, number, number];
}

export const liveGraspConstraint: GraspConstraintState = {
  active: false,
  objectId: null,
  arm: 'right',
  localOffset: [0, -0.02, 0.02],
};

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

export interface ShowcaseCameraTarget {
  position: [number, number, number];
  target: [number, number, number];
}

export const showcaseCameraOverride: { active: ShowcaseCameraTarget | null } = {
  active: null,
};

/**
 * High-frequency mutable state updated inside the 3D simulation loop (useFrame)
 * and sampled at ~10 Hz by UI telemetry/inspector widgets to avoid React re-render overhead on every frame.
 */
export interface LiveFrameState {
  measuredAngles: PoseMap;
  jointVelocities: PoseMap;
  rootPosition: [number, number, number];
  locomotionPose: { x: number; z: number; yaw: number };
  seatedOnBench: boolean;
  unsupportedSit: boolean;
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
  kineticEnergyJ: number;
  potentialEnergyJ: number;
  dynamicFallDetected: boolean;
  centerDepthMeters: number | null;
  backendState: {
    active: boolean;
    engine: string;
    simTime: number;
    physicsHz: number;
    angles: PoseMap;
    velocities: PoseMap;
    torques: PoseMap;
    footContacts?: { left: boolean; right: boolean };
    footForcesN?: { left: number; right: number };
    comWorld?: [number, number, number];
    rootPosition?: [number, number, number];
    rootQuaternion?: [number, number, number, number];
    cubePosition?: [number, number, number];
    fallDetected?: boolean;
  };
  headDetections: DetectedSceneObject[];
  pixelDetections: ImagePixelDetection[];
  lastCapturedFrameDataUrl: string | null;
}

const initialPose = createNeutralPose();
const initialFk = computeForwardKinematics(initialPose);
const initialStability = computeStabilityState(initialPose);

export const liveFrameState: LiveFrameState = {
  measuredAngles: { ...initialPose },
  jointVelocities: Object.fromEntries(Object.keys(initialPose).map((k) => [k, 0])),
  rootPosition: [0, 0, 0],
  locomotionPose: { x: 0, z: 0, yaw: 0 },
  seatedOnBench: false,
  unsupportedSit: false,
  endEffectors: initialFk.endEffectors,
  stability: initialStability,
  fps: 0,
  physicsHz: 0,
  rapierStepCount: 0,
  kineticEnergyJ: 0,
  potentialEnergyJ: 0,
  dynamicFallDetected: false,
  centerDepthMeters: null,
  backendState: {
    active: false,
    engine: 'browser',
    simTime: 0,
    physicsHz: 0,
    angles: {},
    velocities: {},
    torques: {},
  },
  headDetections: [],
  pixelDetections: [],
  lastCapturedFrameDataUrl: null,
};
