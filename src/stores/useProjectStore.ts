import { create } from 'zustand';
import type { AuraProjectData } from '@/types/robotics';
import {
  createDefaultProject,
  deleteStoredProject,
  listStoredProjects,
  saveStoredProject,
  validateProjectJson,
} from '@/services/projectStorage';
import { useRobotStore } from '@/stores/useRobotStore';
import { useSimulationStore } from '@/stores/useSimulationStore';
import { useUiStore } from '@/stores/useUiStore';
import { useTelemetryStore } from '@/stores/useTelemetryStore';

interface ProjectState {
  projects: AuraProjectData[];
  activeProjectId: string;
  activeProjectName: string;
  lastSavedAt: string | null;
  loading: boolean;

  initProjects: () => Promise<void>;
  collectSnapshot: () => AuraProjectData;
  applyProjectData: (proj: AuraProjectData) => void;
  saveCurrentProject: () => Promise<void>;
  createNewProject: (name: string) => Promise<void>;
  loadProject: (id: string) => Promise<void>;
  renameProject: (id: string, newName: string) => Promise<void>;
  deleteProject: (id: string) => Promise<void>;
  importProjectFromJson: (rawJson: string) => Promise<{ ok: boolean; error?: string }>;
}

export const useProjectStore = create<ProjectState>((set, get) => ({
  projects: [],
  activeProjectId: 'proj_default',
  activeProjectName: 'AURA MK-01 Baseline',
  lastSavedAt: null,
  loading: false,

  initProjects: async () => {
    set({ loading: true });
    const rows = await listStoredProjects();
    if (rows.length === 0) {
      const def = createDefaultProject();
      await saveStoredProject(def);
      set({ projects: [def], activeProjectId: def.id, activeProjectName: def.name, loading: false });
      return;
    }
    set({ projects: rows, loading: false });
    const first = rows[0]!;
    get().applyProjectData(first);
  },

  collectSnapshot: () => {
    const robot = useRobotStore.getState();
    const sim = useSimulationStore.getState();
    const ui = useUiStore.getState();
    const existing = get().projects.find((p) => p.id === get().activeProjectId);
    const now = new Date().toISOString();

    return {
      schemaVersion: 1,
      id: get().activeProjectId,
      name: get().activeProjectName,
      createdAt: existing?.createdAt ?? now,
      updatedAt: now,
      robotId: 'aura-mk01',
      jointAngles: { ...robot.targetAngles },
      motorStrengths: { ...robot.motorStrengths },
      jointDampings: { ...robot.jointDampings },
      savedPoses: [...robot.savedPoses],
      motionClips: [...sim.motionClips],
      environment: ui.environment,
      renderMode: ui.renderMode,
      simulationMode: sim.simulationMode,
      physicsConfig: { ...sim.physicsConfig },
      playgroundObjects: [...sim.playgroundObjects],
      cameraState: {
        preset: ui.cameraPreset,
        orthographic: ui.orthographic,
      },
      trainingResults: [...sim.trainingResults],
      uiSettings: {
        qualityPreset: ui.qualityPreset,
        dpr: ui.dpr,
        showGrid: ui.showGrid,
        showGround: ui.showGround,
        showLabels: ui.showLabels,
        showStability: ui.showStability,
        reducedMotion: ui.reducedMotion,
      },
    };
  },

  applyProjectData: (proj) => {
    const robot = useRobotStore.getState();
    const sim = useSimulationStore.getState();
    const ui = useUiStore.getState();

    robot.setPose(proj.jointAngles);
    robot.setMotorConfigs(proj.motorStrengths, proj.jointDampings);
    robot.setSavedPoses(proj.savedPoses);

    sim.setMotionClips(proj.motionClips);
    sim.setSimulationMode(proj.simulationMode);
    sim.setPhysicsConfig(proj.physicsConfig);
    sim.setPlaygroundObjects(proj.playgroundObjects);
    sim.setTrainingResults(proj.trainingResults);

    ui.setEnvironment(proj.environment);
    ui.setRenderMode(proj.renderMode);
    ui.setCameraPreset(proj.cameraState.preset);
    ui.setOrthographic(proj.cameraState.orthographic);
    ui.setQualityPreset(proj.uiSettings.qualityPreset);
    ui.setDpr(proj.uiSettings.dpr);
    ui.setFlag('showGrid', proj.uiSettings.showGrid);
    ui.setFlag('showGround', proj.uiSettings.showGround);
    ui.setFlag('showLabels', proj.uiSettings.showLabels);
    ui.setFlag('showStability', proj.uiSettings.showStability);
    ui.setReducedMotion(proj.uiSettings.reducedMotion);

    set({
      activeProjectId: proj.id,
      activeProjectName: proj.name,
      lastSavedAt: proj.updatedAt,
    });
  },

  saveCurrentProject: async () => {
    const snap = get().collectSnapshot();
    await saveStoredProject(snap);
    const rows = await listStoredProjects();
    set({ projects: rows, lastSavedAt: snap.updatedAt });
    useTelemetryStore.getState().logEvent('success', 'PROJECT', `Saved project "${snap.name}" locally.`);
  },

  createNewProject: async (name) => {
    const cleanName = name.trim() || `AURA Study ${get().projects.length + 1}`;
    const proj = createDefaultProject(`proj_${Date.now()}`, cleanName);
    await saveStoredProject(proj);
    const rows = await listStoredProjects();
    get().applyProjectData(proj);
    set({ projects: rows });
    useTelemetryStore.getState().logEvent('info', 'PROJECT', `Created new project "${cleanName}".`);
  },

  loadProject: async (id) => {
    const found = get().projects.find((p) => p.id === id);
    if (!found) return;
    get().applyProjectData(found);
    useTelemetryStore.getState().logEvent('info', 'PROJECT', `Loaded project "${found.name}".`);
  },

  renameProject: async (id, newName) => {
    const clean = newName.trim();
    if (!clean) return;
    const found = get().projects.find((p) => p.id === id);
    if (!found) return;
    const updated = { ...found, name: clean, updatedAt: new Date().toISOString() };
    await saveStoredProject(updated);
    const rows = await listStoredProjects();
    set((s) => ({
      projects: rows,
      activeProjectName: s.activeProjectId === id ? clean : s.activeProjectName,
    }));
  },

  deleteProject: async (id) => {
    await deleteStoredProject(id);
    const rows = await listStoredProjects();
    if (rows.length === 0) {
      const def = createDefaultProject();
      await saveStoredProject(def);
      get().applyProjectData(def);
      set({ projects: [def] });
      return;
    }
    set({ projects: rows });
    if (get().activeProjectId === id) {
      get().applyProjectData(rows[0]!);
    }
  },

  importProjectFromJson: async (rawJson) => {
    try {
      const parsed = JSON.parse(rawJson);
      const result = validateProjectJson(parsed);
      if (!result.ok) {
        return { ok: false, error: result.error };
      }
      const imported: AuraProjectData = {
        ...result.data,
        id: `proj_imp_${Date.now()}`,
        updatedAt: new Date().toISOString(),
      };
      await saveStoredProject(imported);
      const rows = await listStoredProjects();
      get().applyProjectData(imported);
      set({ projects: rows });
      useTelemetryStore.getState().logEvent('success', 'PROJECT', `Imported project "${imported.name}".`);
      return { ok: true };
    } catch (err) {
      return { ok: false, error: err instanceof Error ? err.message : 'Invalid JSON syntax.' };
    }
  },
}));
