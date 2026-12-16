import { z } from 'zod';
import type { AuraProjectData, PlaygroundObject } from '@/types/robotics';
import { BUILTIN_POSE_PRESETS, createNeutralPose } from '@/robotics/joints/jointConfig';
import { BUILTIN_MOTION_CLIPS } from '@/robotics/motion/motionPresets';

const vec3Schema = z.tuple([z.number(), z.number(), z.number()]);

const PlaygroundObjectSchema = z.object({
  id: z.string().min(1),
  name: z.string().min(1),
  type: z.enum(['cube', 'sphere', 'ramp', 'platform', 'obstacle', 'table', 'chair', 'container']),
  position: vec3Schema,
  rotation: vec3Schema,
  scale: vec3Schema,
  massKg: z.number().positive(),
  color: z.string().min(1),
  isStatic: z.boolean(),
  restitution: z.number().min(0).max(1),
  friction: z.number().min(0).max(5),
});

const PosePresetSchema = z.object({
  id: z.string().min(1),
  name: z.string().min(1),
  description: z.string(),
  angles: z.record(z.string(), z.number()),
});

const KeyframeSchema = z.object({
  id: z.string().min(1),
  time: z.number().min(0),
  angles: z.record(z.string(), z.number()),
  easing: z.enum(['linear', 'smooth']),
});

const MotionClipSchema = z.object({
  id: z.string().min(1),
  name: z.string().min(1),
  description: z.string(),
  duration: z.number().positive(),
  loop: z.boolean(),
  isKeyframedAnimation: z.boolean(),
  keyframes: z.array(KeyframeSchema),
});

const TrialResultSchema = z.object({
  id: z.string(),
  trialIndex: z.number().int().nonnegative(),
  taskName: z.string(),
  targetPosition: vec3Schema,
  damping: z.number(),
  stepSize: z.number(),
  maxIterations: z.number().int().positive(),
  completed: z.boolean(),
  finalErrorMeters: z.number(),
  executionTimeMs: z.number(),
  iterationsUsed: z.number().int().nonnegative(),
});

export const AuraProjectSchema = z.object({
  schemaVersion: z.number().int().min(1),
  id: z.string().min(1),
  name: z.string().min(1).max(120),
  updatedAt: z.string(),
  createdAt: z.string(),
  robotId: z.enum(['aura-mk01', 'aura-mk02']),
  jointAngles: z.record(z.string(), z.number()),
  motorStrengths: z.record(z.string(), z.number()).optional(),
  jointDampings: z.record(z.string(), z.number()).optional(),
  savedPoses: z.array(PosePresetSchema),
  motionClips: z.array(MotionClipSchema),
  environment: z.enum(['dark_studio', 'white_lab', 'warehouse']),
  renderMode: z.enum(['solid', 'wireframe', 'xray', 'skeleton']),
  simulationMode: z.enum(['kinematic', 'dynamic']),
  physicsConfig: z.object({
    gravity: z.number(),
    friction: z.number(),
    restitution: z.number(),
    motorStrength: z.number(),
    jointDamping: z.number(),
    simSpeed: z.number().positive(),
  }),
  playgroundObjects: z.array(PlaygroundObjectSchema),
  cameraState: z.object({
    preset: z.enum(['isometric', 'front', 'back', 'left', 'right', 'top']),
    orthographic: z.boolean(),
  }),
  trainingResults: z.array(TrialResultSchema),
  uiSettings: z.object({
    qualityPreset: z.enum(['low', 'medium', 'high', 'ultra']),
    dpr: z.number().min(0.5).max(2.5),
    showGrid: z.boolean(),
    showGround: z.boolean(),
    showLabels: z.boolean(),
    showStability: z.boolean(),
    reducedMotion: z.boolean(),
  }),
});

export function createDefaultPlaygroundObjects(): PlaygroundObject[] {
  return [
    {
      id: 'obj_workbench_table',
      name: 'Inspection Workbench',
      type: 'table',
      position: [0.0, 0.37, 0.56],
      rotation: [0, 0, 0],
      scale: [0.88, 0.74, 0.42],
      massKg: 45,
      color: '#2A3139',
      isStatic: true,
      restitution: 0.1,
      friction: 0.8,
    },
    {
      id: 'obj_red_cube',
      name: 'Red Calibration Cube',
      type: 'cube',
      position: [-0.20, 0.785, 0.43],
      rotation: [0, 0.2, 0],
      scale: [0.09, 0.09, 0.09],
      massKg: 0.55,
      color: '#EF5350',
      isStatic: false,
      restitution: 0.25,
      friction: 0.7,
    },
    {
      id: 'obj_green_sphere',
      name: 'Green Target Sphere',
      type: 'sphere',
      position: [0.27, 0.785, 0.45],
      rotation: [0, 0, 0],
      scale: [0.09, 0.09, 0.09],
      massKg: 0.45,
      color: '#76E34D',
      isStatic: false,
      restitution: 0.45,
      friction: 0.6,
    },
    {
      id: 'obj_amber_box',
      name: 'Amber Payload Block',
      type: 'cube',
      position: [-0.04, 0.783, 0.47],
      rotation: [0, -0.35, 0],
      scale: [0.085, 0.085, 0.085],
      massKg: 0.5,
      color: '#F5B942',
      isStatic: false,
      restitution: 0.2,
      friction: 0.75,
    },
    {
      id: 'obj_target_bin',
      name: 'Target Tote Container',
      type: 'container',
      position: [0.08, 0.785, 0.43],
      rotation: [0, 0, 0],
      scale: [0.19, 0.09, 0.19],
      massKg: 2.5,
      color: '#1F2730',
      isStatic: true,
      restitution: 0.1,
      friction: 0.85,
    },
    {
      id: 'obj_inspection_bench',
      name: 'Inspection Bench',
      type: 'chair',
      position: [0.0, 0.2225, -0.32],
      rotation: [0, 0, 0],
      scale: [0.48, 0.445, 0.32],
      massKg: 28,
      color: '#232A32',
      isStatic: true,
      restitution: 0.1,
      friction: 0.85,
    },
  ];
}

export function createDefaultProject(id = 'proj_default', name = 'AURA MK-02 Baseline'): AuraProjectData {
  const now = new Date().toISOString();
  return {
    schemaVersion: 2,
    id,
    name,
    createdAt: now,
    updatedAt: now,
    robotId: 'aura-mk02',
    jointAngles: createNeutralPose(),
    savedPoses: [...BUILTIN_POSE_PRESETS],
    motionClips: [...BUILTIN_MOTION_CLIPS],
    environment: 'dark_studio',
    renderMode: 'solid',
    simulationMode: 'kinematic',
    physicsConfig: {
      gravity: -9.81,
      friction: 0.85,
      restitution: 0.2,
      motorStrength: 1.0,
      jointDamping: 1.0,
      simSpeed: 1.0,
    },
    playgroundObjects: createDefaultPlaygroundObjects(),
    cameraState: {
      preset: 'isometric',
      orthographic: false,
    },
    trainingResults: [],
    uiSettings: {
      qualityPreset: 'high',
      dpr: 1.5,
      showGrid: true,
      showGround: true,
      showLabels: false,
      showStability: false,
      reducedMotion: false,
    },
  };
}

export function validateProjectJson(raw: unknown): { ok: true; data: AuraProjectData } | { ok: false; error: string } {
  const parsed = AuraProjectSchema.safeParse(raw);
  if (!parsed.success) {
    const firstIssue = parsed.error.issues[0];
    return {
      ok: false,
      error: firstIssue
        ? `Invalid project schema at ${firstIssue.path.join('.') || 'root'}: ${firstIssue.message}`
        : 'Invalid project JSON schema.',
    };
  }
  return { ok: true, data: parsed.data };
}

const DB_NAME = 'aura_robotics_workstation_db';
const DB_VERSION = 1;
const STORE_NAME = 'projects';
const LS_FALLBACK_KEY = 'aura_robotics_projects_fallback_v1';

function hasIndexedDB(): boolean {
  return typeof indexedDB !== 'undefined';
}

function openDB(): Promise<IDBDatabase> {
  return new Promise((resolve, reject) => {
    const req = indexedDB.open(DB_NAME, DB_VERSION);
    req.onupgradeneeded = () => {
      const db = req.result;
      if (!db.objectStoreNames.contains(STORE_NAME)) {
        db.createObjectStore(STORE_NAME, { keyPath: 'id' });
      }
    };
    req.onsuccess = () => resolve(req.result);
    req.onerror = () => reject(req.error);
  });
}

function readFallbackMap(): Record<string, AuraProjectData> {
  try {
    const raw = localStorage.getItem(LS_FALLBACK_KEY);
    if (!raw) return {};
    return JSON.parse(raw) as Record<string, AuraProjectData>;
  } catch {
    return {};
  }
}

function writeFallbackMap(map: Record<string, AuraProjectData>): void {
  try {
    localStorage.setItem(LS_FALLBACK_KEY, JSON.stringify(map));
  } catch {
    // ignore quota issues in restricted tests
  }
}

export async function listStoredProjects(): Promise<AuraProjectData[]> {
  if (!hasIndexedDB()) {
    return Object.values(readFallbackMap()).sort((a, b) => b.updatedAt.localeCompare(a.updatedAt));
  }
  try {
    const db = await openDB();
    return await new Promise((resolve, reject) => {
      const tx = db.transaction(STORE_NAME, 'readonly');
      const store = tx.objectStore(STORE_NAME);
      const req = store.getAll();
      req.onsuccess = () => {
        const rows = (req.result as AuraProjectData[]) ?? [];
        resolve(rows.sort((a, b) => b.updatedAt.localeCompare(a.updatedAt)));
      };
      req.onerror = () => reject(req.error);
    });
  } catch {
    return Object.values(readFallbackMap());
  }
}

export async function saveStoredProject(project: AuraProjectData): Promise<void> {
  const stamped: AuraProjectData = { ...project, updatedAt: new Date().toISOString() };
  if (!hasIndexedDB()) {
    const map = readFallbackMap();
    map[stamped.id] = stamped;
    writeFallbackMap(map);
    return;
  }
  try {
    const db = await openDB();
    await new Promise<void>((resolve, reject) => {
      const tx = db.transaction(STORE_NAME, 'readwrite');
      tx.objectStore(STORE_NAME).put(stamped);
      tx.oncomplete = () => resolve();
      tx.onerror = () => reject(tx.error);
    });
  } catch {
    const map = readFallbackMap();
    map[stamped.id] = stamped;
    writeFallbackMap(map);
  }
}

export async function deleteStoredProject(id: string): Promise<void> {
  if (!hasIndexedDB()) {
    const map = readFallbackMap();
    delete map[id];
    writeFallbackMap(map);
    return;
  }
  try {
    const db = await openDB();
    await new Promise<void>((resolve, reject) => {
      const tx = db.transaction(STORE_NAME, 'readwrite');
      tx.objectStore(STORE_NAME).delete(id);
      tx.oncomplete = () => resolve();
      tx.onerror = () => reject(tx.error);
    });
  } catch {
    const map = readFallbackMap();
    delete map[id];
    writeFallbackMap(map);
  }
}
