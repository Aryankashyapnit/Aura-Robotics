export type RotationAxis = 'x' | 'y' | 'z';

export type JointCategory =
  | 'Head & Neck'
  | 'Spine & Waist'
  | 'Left Arm'
  | 'Right Arm'
  | 'Left Leg'
  | 'Right Leg'
  | 'Hands & Fingers';

export interface JointDefinition {
  id: string;
  label: string;
  category: JointCategory;
  parentLink: string;
  childLink: string;
  axis: RotationAxis;
  minAngle: number; // radians
  maxAngle: number; // radians
  defaultAngle: number; // radians
  maxVelocity: number; // rad/s
  defaultMotorStrength: number; // conceptual N*m / PD stiffness
  defaultDamping: number; // conceptual N*m*s/rad
  mirrorPartnerId?: string;
  mirrorSign?: 1 | -1;
}

export interface JointRuntimeState {
  targetAngle: number;
  currentAngle: number;
  velocity: number;
  motorStrength: number;
  damping: number;
  torqueEstimateNm: number; // clearly labeled conceptual PD estimate
  atLimit: boolean;
}

export type ComponentCategory =
  | 'Structural Frame'
  | 'Actuators'
  | 'Body Panels'
  | 'Sensors'
  | 'Power System'
  | 'Computing Module'
  | 'Mechanical Joints';

export interface RobotComponentSpec {
  id: string;
  label: string;
  category: ComponentCategory;
  linkId: string;
  parentNodeId: string;
  explodeVector: [number, number, number];
  conceptualMassKg: number;
  materialRole: string;
  description: string;
  connections: string[];
}

export interface LinkMassSpec {
  linkId: string;
  label: string;
  parentJointId: string | null;
  conceptualMassKg: number;
  localComOffset: [number, number, number];
  dimensionsMeters: [number, number, number];
}

export type RenderMode = 'solid' | 'wireframe' | 'xray' | 'skeleton';

export type EnvironmentPreset = 'dark_studio' | 'white_lab' | 'warehouse';

export type CameraPreset = 'isometric' | 'front' | 'back' | 'left' | 'right' | 'top';

export type SimulationMode = 'kinematic' | 'dynamic';

export type QualityPreset = 'low' | 'medium' | 'high' | 'ultra';

export interface GpuCapabilitiesInfo {
  renderer: string;
  vendor: string;
  maxTextureSize: number;
  maxSamples: number;
  hardwareTier: 'software' | 'integrated' | 'dedicated';
  recommendedPreset: QualityPreset;
}

export type ModuleId =
  | 'overview'
  | 'studio'
  | 'anatomy'
  | 'motion'
  | 'physics'
  | 'vision'
  | 'mission-control'
  | 'training'
  | 'telemetry'
  | 'settings';

export type PoseMap = Record<string, number>;

export interface PosePreset {
  id: string;
  name: string;
  description: string;
  angles: PoseMap;
  rootPosition?: [number, number, number];
}

export interface Keyframe {
  id: string;
  time: number; // seconds
  angles: PoseMap;
  easing: 'linear' | 'smooth';
  rootPosition?: [number, number, number];
}

export interface MotionClip {
  id: string;
  name: string;
  description: string;
  duration: number;
  loop: boolean;
  isKeyframedAnimation: boolean;
  keyframes: Keyframe[];
}

export type PlaygroundObjectType =
  | 'cube'
  | 'sphere'
  | 'ramp'
  | 'platform'
  | 'obstacle'
  | 'table'
  | 'chair'
  | 'container';

export interface PlaygroundObject {
  id: string;
  name: string;
  type: PlaygroundObjectType;
  position: [number, number, number];
  rotation: [number, number, number];
  scale: [number, number, number];
  massKg: number;
  color: string;
  isStatic: boolean;
  restitution: number;
  friction: number;
}

export interface ContactPoint {
  foot: 'left' | 'right';
  position: [number, number, number];
  normalForceN: number;
  inContact: boolean;
}

export interface StabilityState {
  comWorld: [number, number, number];
  comGroundProjection: [number, number];
  supportPolygon: [number, number][];
  isStaticallyStable: boolean;
  marginToEdgeMeters: number;
  leftFootContact: boolean;
  rightFootContact: boolean;
  contactPoints: ContactPoint[];
  bodyOrientationDeg: [number, number, number];
}

export interface TelemetrySample {
  timestamp: number;
  simTime: number;
  fps: number;
  physicsHz: number;
  comX: number;
  comY: number;
  comZ: number;
  rightHandX: number;
  rightHandY: number;
  rightHandZ: number;
  ikTargetErrorMeters: number | null;
  activeJointAngleDeg: number;
  activeJointVelocityDeg: number;
  activeJointTorqueEstNm: number;
  bodyPitchDeg: number;
  bodyRollDeg: number;
  leftFootContact: boolean;
  rightFootContact: boolean;
  staticallyStable: boolean;
}

export interface ConsoleEvent {
  id: string;
  timestamp: string;
  level: 'info' | 'warn' | 'error' | 'success';
  source: string;
  message: string;
}

export interface DetectedSceneObject {
  id: string;
  label: string;
  category: string;
  bbox2d: [number, number, number, number]; // x, y, w, h normalized 0..1
  distanceMeters: number;
  worldPosition: [number, number, number];
  source: 'simulated_ground_truth';
}

export interface TrialResult {
  id: string;
  trialIndex: number;
  taskName: string;
  targetPosition: [number, number, number];
  damping: number;
  stepSize: number;
  maxIterations: number;
  completed: boolean;
  finalErrorMeters: number;
  executionTimeMs: number;
  iterationsUsed: number;
}

export interface AuraProjectData {
  schemaVersion: number;
  id: string;
  name: string;
  updatedAt: string;
  createdAt: string;
  robotId: 'aura-mk01' | 'aura-mk02';
  jointAngles: PoseMap;
  motorStrengths?: Record<string, number>;
  jointDampings?: Record<string, number>;
  savedPoses: PosePreset[];
  motionClips: MotionClip[];
  environment: EnvironmentPreset;
  renderMode: RenderMode;
  simulationMode: SimulationMode;
  physicsConfig: {
    gravity: number;
    friction: number;
    restitution: number;
    motorStrength: number;
    jointDamping: number;
    simSpeed: number;
  };
  playgroundObjects: PlaygroundObject[];
  cameraState: {
    preset: CameraPreset;
    orthographic: boolean;
  };
  trainingResults: TrialResult[];
  uiSettings: {
    qualityPreset: QualityPreset;
    dpr: number;
    showGrid: boolean;
    showGround: boolean;
    showLabels: boolean;
    showStability: boolean;
    reducedMotion: boolean;
  };
}
