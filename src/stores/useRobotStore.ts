import { create } from 'zustand';
import type { PoseMap, PosePreset } from '@/types/robotics';
import {
  BUILTIN_POSE_PRESETS,
  JOINT_DEFINITIONS,
  JOINT_MAP,
  clampJointAngle,
  clampPose,
  createNeutralPose,
  mirrorPose,
} from '@/robotics/joints/jointConfig';

export interface IkState {
  enabled: boolean;
  arm: 'left' | 'right';
  target: [number, number, number];
  includeWaist: boolean;
  damping: number;
  lastErrorMeters: number;
  converged: boolean;
}

interface RobotState {
  targetAngles: PoseMap;
  motorStrengths: Record<string, number>;
  jointDampings: Record<string, number>;
  selectedJointId: string;
  selectedComponentId: string | null;
  explodedFactor: number; // 0..1
  savedPoses: PosePreset[];
  ik: IkState;

  setJointAngle: (jointId: string, angleRad: number) => void;
  setPose: (pose: PoseMap) => void;
  resetToNeutral: () => void;
  resetToZero: () => void;
  mirrorFromSide: (side: 'l' | 'r') => void;
  setMotorStrength: (jointId: string, strength: number) => void;
  setJointDamping: (jointId: string, damping: number) => void;
  setMotorConfigs: (strengths?: Record<string, number>, dampings?: Record<string, number>) => void;
  selectJoint: (jointId: string) => void;
  selectComponent: (componentId: string | null) => void;
  setExplodedFactor: (value: number) => void;
  saveCurrentPose: (name: string, description?: string) => void;
  loadPosePreset: (presetId: string) => void;
  setSavedPoses: (poses: PosePreset[]) => void;
  setIkConfig: (patch: Partial<IkState>) => void;
}

const defaultStrengths: Record<string, number> = Object.fromEntries(
  JOINT_DEFINITIONS.map((j) => [j.id, j.defaultMotorStrength]),
);
const defaultDampings: Record<string, number> = Object.fromEntries(
  JOINT_DEFINITIONS.map((j) => [j.id, j.defaultDamping]),
);

export const useRobotStore = create<RobotState>((set, get) => ({
  targetAngles: createNeutralPose(),
  motorStrengths: defaultStrengths,
  jointDampings: defaultDampings,
  selectedJointId: 'j_r_shoulder_pitch',
  selectedComponentId: null,
  explodedFactor: 0,
  savedPoses: [...BUILTIN_POSE_PRESETS],
  ik: {
    enabled: false,
    arm: 'right',
    target: [-0.24, 1.05, 0.42],
    includeWaist: false,
    damping: 0.06,
    lastErrorMeters: 0,
    converged: true,
  },

  setJointAngle: (jointId, angleRad) => {
    const clamped = clampJointAngle(jointId, angleRad);
    set((state) => ({
      targetAngles: { ...state.targetAngles, [jointId]: clamped },
    }));
  },

  setPose: (pose) => {
    set({ targetAngles: clampPose(pose) });
  },

  resetToNeutral: () => {
    set({ targetAngles: createNeutralPose() });
  },

  resetToZero: () => {
    const zeroPose = Object.fromEntries(JOINT_DEFINITIONS.map((j) => [j.id, 0]));
    set({ targetAngles: clampPose(zeroPose) });
  },

  mirrorFromSide: (side) => {
    set((state) => ({
      targetAngles: mirrorPose(state.targetAngles, side),
    }));
  },

  setMotorStrength: (jointId, strength) => {
    const safe = Math.max(1, Math.min(400, strength));
    set((state) => ({
      motorStrengths: { ...state.motorStrengths, [jointId]: safe },
    }));
  },

  setJointDamping: (jointId, damping) => {
    const safe = Math.max(0.1, Math.min(50, damping));
    set((state) => ({
      jointDampings: { ...state.jointDampings, [jointId]: safe },
    }));
  },

  setMotorConfigs: (strengths, dampings) => {
    set({
      motorStrengths: strengths ? { ...defaultStrengths, ...strengths } : { ...defaultStrengths },
      jointDampings: dampings ? { ...defaultDampings, ...dampings } : { ...defaultDampings },
    });
  },

  selectJoint: (jointId) => {
    if (!JOINT_MAP[jointId]) return;
    set({ selectedJointId: jointId });
  },

  selectComponent: (componentId) => {
    set({ selectedComponentId: componentId });
  },

  setExplodedFactor: (value) => {
    set({ explodedFactor: Math.max(0, Math.min(1, value)) });
  },

  saveCurrentPose: (name, description = 'User captured posture') => {
    const trimmed = name.trim();
    if (!trimmed) return;
    const preset: PosePreset = {
      id: `pose_user_${Date.now()}`,
      name: trimmed,
      description,
      angles: { ...get().targetAngles },
    };
    set((state) => ({
      savedPoses: [...state.savedPoses, preset],
    }));
  },

  loadPosePreset: (presetId) => {
    const found = get().savedPoses.find((p) => p.id === presetId);
    if (!found) return;
    set({ targetAngles: clampPose(found.angles) });
  },

  setSavedPoses: (poses) => {
    set({ savedPoses: poses });
  },

  setIkConfig: (patch) => {
    set((state) => ({
      ik: { ...state.ik, ...patch },
    }));
  },
}));
