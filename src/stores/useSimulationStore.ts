import { create } from 'zustand';
import type {
  Keyframe,
  MotionClip,
  PlaygroundObject,
  PlaygroundObjectType,
  SimulationMode,
  TrialResult,
} from '@/types/robotics';
import { BUILTIN_MOTION_CLIPS } from '@/robotics/motion/motionPresets';
import { createDefaultPlaygroundObjects } from '@/services/projectStorage';
import type { BackendConnectionState } from '@/services/backendBridge';

export interface PhysicsConfig {
  gravity: number;
  friction: number;
  restitution: number;
  motorStrength: number;
  jointDamping: number;
  simSpeed: number;
}

interface SimulationState {
  simulationMode: SimulationMode;
  isPlaying: boolean;
  emergencyStopped: boolean;
  simTime: number;
  stepRequestCount: number;
  physicsResetNonce: number;

  // Motion playback & editor
  motionClips: MotionClip[];
  activeClipId: string;
  playbackTime: number;
  playbackLoop: boolean;
  isClipPlaying: boolean;
  isRecordingClip: boolean;
  recordedKeyframes: Keyframe[];

  // Physics world & playground
  physicsConfig: PhysicsConfig;
  playgroundObjects: PlaygroundObject[];

  // Training results
  trainingResults: TrialResult[];

  // Optional external backend bridge
  backendStatus: BackendConnectionState;
  backendEngine: 'browser' | 'mujoco_ws';
  backendDetail: string;

  setSimulationMode: (mode: SimulationMode) => void;
  togglePlay: () => void;
  setPlaying: (playing: boolean) => void;
  stepSimulation: (dt?: number) => void;
  emergencyStop: () => void;
  clearEmergencyStop: () => void;
  resetSimulation: () => void;
  advanceSimTime: (dt: number) => void;

  // Motion controls
  setActiveClip: (clipId: string) => void;
  setClipPlaying: (playing: boolean) => void;
  setPlaybackTime: (time: number) => void;
  setPlaybackLoop: (loop: boolean) => void;
  addKeyframeToActiveClip: (kf: Keyframe) => void;
  deleteKeyframeFromActiveClip: (kfId: string) => void;
  toggleKeyframeEasing: (kfId: string) => void;
  importMotionClip: (clip: MotionClip) => void;
  setMotionClips: (clips: MotionClip[]) => void;
  startRecordingClip: () => void;
  stopRecordingClip: (name: string) => void;
  appendRecordedSample: (angles: Record<string, number>) => void;

  // Physics playground
  setPhysicsConfig: (patch: Partial<PhysicsConfig>) => void;
  spawnPlaygroundObject: (type: PlaygroundObjectType, customPos?: [number, number, number]) => void;
  updatePlaygroundObjectMass: (id: string, massKg: number) => void;
  removePlaygroundObject: (id: string) => void;
  resetPlaygroundObjects: () => void;
  setPlaygroundObjects: (objs: PlaygroundObject[]) => void;

  // Training
  addTrainingResults: (results: TrialResult[]) => void;
  clearTrainingResults: () => void;
  setTrainingResults: (results: TrialResult[]) => void;

  // Backend
  setBackendStatus: (status: BackendConnectionState, detail?: string) => void;
  setBackendEngine: (engine: 'browser' | 'mujoco_ws') => void;
}

const OBJECT_COLORS = ['#EF5350', '#76E34D', '#F5B942', '#38BDF8', '#929BA5'];

export const useSimulationStore = create<SimulationState>((set, get) => ({
  simulationMode: 'kinematic',
  isPlaying: true,
  emergencyStopped: false,
  simTime: 0,
  stepRequestCount: 0,
  physicsResetNonce: 0,

  motionClips: [...BUILTIN_MOTION_CLIPS],
  activeClipId: 'clip_wave',
  playbackTime: 0,
  playbackLoop: false,
  isClipPlaying: false,
  isRecordingClip: false,
  recordedKeyframes: [],

  physicsConfig: {
    gravity: -9.81,
    friction: 0.85,
    restitution: 0.2,
    motorStrength: 1.0,
    jointDamping: 1.0,
    simSpeed: 1.0,
  },
  playgroundObjects: createDefaultPlaygroundObjects(),
  trainingResults: [],

  backendStatus: 'disconnected',
  backendEngine: 'browser',
  backendDetail: 'Running local browser physics & kinematics',

  setSimulationMode: (mode) => {
    set((s) => ({
      simulationMode: mode,
      isClipPlaying: mode === 'dynamic' ? false : s.isClipPlaying,
      physicsResetNonce: s.physicsResetNonce + 1,
    }));
  },

  togglePlay: () => {
    const s = get();
    if (s.emergencyStopped) return;
    set({ isPlaying: !s.isPlaying });
  },

  setPlaying: (playing) => {
    if (get().emergencyStopped && playing) return;
    set({ isPlaying: playing });
  },

  stepSimulation: (dt = 1 / 60) => {
    set((s) => ({
      isPlaying: false,
      simTime: s.simTime + dt * s.physicsConfig.simSpeed,
      stepRequestCount: s.stepRequestCount + 1,
    }));
  },

  emergencyStop: () => {
    set({
      emergencyStopped: true,
      isPlaying: false,
      isClipPlaying: false,
      isRecordingClip: false,
    });
  },

  clearEmergencyStop: () => {
    set({ emergencyStopped: false });
  },

  resetSimulation: () => {
    set((s) => ({
      emergencyStopped: false,
      isPlaying: true,
      isClipPlaying: false,
      playbackTime: 0,
      simTime: 0,
      physicsResetNonce: s.physicsResetNonce + 1,
    }));
  },

  advanceSimTime: (dt) => {
    set((s) => ({ simTime: s.simTime + dt }));
  },

  setActiveClip: (clipId) => {
    const clip = get().motionClips.find((c) => c.id === clipId);
    if (!clip) return;
    set({ activeClipId: clipId, playbackTime: 0, playbackLoop: clip.loop });
  },

  setClipPlaying: (playing) => {
    if (get().emergencyStopped && playing) return;
    set({ isClipPlaying: playing });
  },

  setPlaybackTime: (time) => {
    set({ playbackTime: Math.max(0, time) });
  },

  setPlaybackLoop: (loop) => {
    set({ playbackLoop: loop });
  },

  addKeyframeToActiveClip: (kf) => {
    set((s) => ({
      motionClips: s.motionClips.map((c) => {
        if (c.id !== s.activeClipId) return c;
        const nextKfs = [...c.keyframes.filter((k) => Math.abs(k.time - kf.time) > 0.04), kf].sort(
          (a, b) => a.time - b.time,
        );
        const maxT = Math.max(c.duration, kf.time);
        return { ...c, duration: maxT, keyframes: nextKfs };
      }),
    }));
  },

  deleteKeyframeFromActiveClip: (kfId) => {
    set((s) => ({
      motionClips: s.motionClips.map((c) => {
        if (c.id !== s.activeClipId) return c;
        return { ...c, keyframes: c.keyframes.filter((k) => k.id !== kfId) };
      }),
    }));
  },

  toggleKeyframeEasing: (kfId) => {
    set((s) => ({
      motionClips: s.motionClips.map((c) => {
        if (c.id !== s.activeClipId) return c;
        return {
          ...c,
          keyframes: c.keyframes.map((k) =>
            k.id === kfId ? { ...k, easing: k.easing === 'smooth' ? 'linear' : 'smooth' } : k,
          ),
        };
      }),
    }));
  },

  importMotionClip: (clip) => {
    set((s) => ({
      motionClips: [...s.motionClips.filter((c) => c.id !== clip.id), clip],
      activeClipId: clip.id,
      playbackTime: 0,
    }));
  },

  setMotionClips: (clips) => {
    set({ motionClips: clips });
  },

  startRecordingClip: () => {
    set({ isRecordingClip: true, recordedKeyframes: [], playbackTime: 0 });
  },

  stopRecordingClip: (name) => {
    const { recordedKeyframes, motionClips } = get();
    if (recordedKeyframes.length === 0) {
      set({ isRecordingClip: false });
      return;
    }
    const baseT = recordedKeyframes[0]!.time;
    const normalized = recordedKeyframes.map((k, idx) => ({
      ...k,
      id: `rec_${idx}_${Date.now()}`,
      time: Number((k.time - baseT).toFixed(2)),
    }));
    const dur = Math.max(0.5, normalized[normalized.length - 1]!.time);
    const clip: MotionClip = {
      id: `clip_rec_${Date.now()}`,
      name: name.trim() || `Recorded Motion ${motionClips.length + 1}`,
      description: 'User-recorded kinematic pose sequence.',
      duration: dur,
      loop: false,
      isKeyframedAnimation: true,
      keyframes: normalized,
    };
    set({
      isRecordingClip: false,
      recordedKeyframes: [],
      motionClips: [...motionClips, clip],
      activeClipId: clip.id,
      playbackTime: 0,
    });
  },

  appendRecordedSample: (angles) => {
    set((s) => {
      if (!s.isRecordingClip) return s;
      const last = s.recordedKeyframes[s.recordedKeyframes.length - 1];
      if (last && s.simTime >= last.time && s.simTime - last.time < 0.15) return s;
      const nextTime = last && s.simTime < last.time ? last.time + 0.15 : s.simTime;
      return {
        recordedKeyframes: [
          ...s.recordedKeyframes,
          {
            id: `rk_${Date.now()}_${s.recordedKeyframes.length}`,
            time: nextTime,
            angles: { ...angles },
            easing: 'smooth',
          },
        ],
      };
    });
  },

  setPhysicsConfig: (patch) => {
    set((s) => ({
      physicsConfig: { ...s.physicsConfig, ...patch },
    }));
  },

  spawnPlaygroundObject: (type, customPos) => {
    const idx = get().playgroundObjects.length;
    const color = OBJECT_COLORS[idx % OBJECT_COLORS.length]!;
    const xJitter = ((idx % 5) - 2) * 0.24;
      const pos: [number, number, number] =
      customPos ??
      (type === 'platform'
        ? [0.65, 0.25, 0.4]
        : type === 'ramp'
          ? [-0.75, 0.18, 0.45]
          : type === 'table'
            ? [0.0, 0.36, 0.82]
            : type === 'chair'
              ? [0.0, 0.24, -0.26]
              : type === 'container'
                ? [0.22, 0.72, 0.56]
                : [xJitter, 1.35, 0.52]);

    const defaults: Record<
      PlaygroundObjectType,
      { scale: [number, number, number]; mass: number; isStatic: boolean; rot: [number, number, number] }
    > = {
      cube: { scale: [0.14, 0.14, 0.14], mass: 1.2, isStatic: false, rot: [0, 0, 0] },
      sphere: { scale: [0.14, 0.14, 0.14], mass: 0.9, isStatic: false, rot: [0, 0, 0] },
      ramp: { scale: [0.65, 0.12, 0.95], mass: 20, isStatic: true, rot: [0.28, 0, 0] },
      platform: { scale: [0.75, 0.12, 0.75], mass: 30, isStatic: true, rot: [0, 0, 0] },
      obstacle: { scale: [0.24, 0.52, 0.24], mass: 12, isStatic: false, rot: [0, 0, 0] },
      table: { scale: [0.9, 0.72, 0.48], mass: 45, isStatic: true, rot: [0, 0, 0] },
      chair: { scale: [0.46, 0.48, 0.34], mass: 28, isStatic: true, rot: [0, 0, 0] },
      container: { scale: [0.24, 0.12, 0.24], mass: 3.5, isStatic: true, rot: [0, 0, 0] },
    };
    const cfg = defaults[type];
    const newObj: PlaygroundObject = {
      id: `obj_${type}_${Date.now()}_${idx}`,
      name: `${type.charAt(0).toUpperCase() + type.slice(1)} #${idx + 1}`,
      type,
      position: pos,
      rotation: cfg.rot,
      scale: cfg.scale,
      massKg: cfg.mass,
      color,
      isStatic: cfg.isStatic,
      restitution: get().physicsConfig.restitution,
      friction: get().physicsConfig.friction,
    };
    set((s) => ({
      playgroundObjects: [...s.playgroundObjects, newObj],
    }));
  },

  updatePlaygroundObjectMass: (id, massKg) => {
    const safeMass = Math.max(0.05, Math.min(200, massKg));
    set((s) => ({
      playgroundObjects: s.playgroundObjects.map((o) => (o.id === id ? { ...o, massKg: safeMass } : o)),
    }));
  },

  removePlaygroundObject: (id) => {
    set((s) => ({
      playgroundObjects: s.playgroundObjects.filter((o) => o.id !== id),
    }));
  },

  resetPlaygroundObjects: () => {
    set((s) => ({
      playgroundObjects: createDefaultPlaygroundObjects(),
      physicsResetNonce: s.physicsResetNonce + 1,
    }));
  },

  setPlaygroundObjects: (objs) => {
    set({ playgroundObjects: objs });
  },

  addTrainingResults: (results) => {
    set((s) => ({
      trainingResults: [...s.trainingResults, ...results],
    }));
  },

  clearTrainingResults: () => {
    set({ trainingResults: [] });
  },

  setTrainingResults: (results) => {
    set({ trainingResults: results });
  },

  setBackendStatus: (status, detail = '') => {
    set({
      backendStatus: status,
      backendDetail: detail || (status === 'connected' ? 'MuJoCo WebSocket stream active' : 'Browser local engine'),
      backendEngine: status === 'connected' ? 'mujoco_ws' : 'browser',
    });
  },

  setBackendEngine: (engine) => {
    set({ backendEngine: engine });
  },
}));
