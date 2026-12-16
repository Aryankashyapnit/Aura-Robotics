import { create } from 'zustand';
import type {
  CameraPreset,
  EnvironmentPreset,
  GpuCapabilitiesInfo,
  ModuleId,
  QualityPreset,
  RenderMode,
} from '@/types/robotics';

export interface VisionSettings {
  fov: number;
  width: number;
  height: number;
  mode: 'rgb' | 'depth';
  showGroundTruthBoxes: boolean;
  showPixelCvBoxes: boolean;
  trackingTargetId: string | null;
}

interface UiState {
  activeModule: ModuleId;
  environment: EnvironmentPreset;
  renderMode: RenderMode;
  cameraPreset: CameraPreset;
  cameraResetNonce: number;
  orthographic: boolean;
  showGrid: boolean;
  showGround: boolean;
  showAxes: boolean;
  showLabels: boolean;
  showStability: boolean;
  showColliders: boolean;

  qualityPreset: QualityPreset;
  dpr: number;
  reducedMotion: boolean;
  webglSupported: boolean;
  webgpuAvailable: boolean;
  gpuInfo: GpuCapabilitiesInfo | null;

  leftSidebarCollapsed: boolean;
  rightInspectorCollapsed: boolean;
  bottomDockCollapsed: boolean;
  rightInspectorWidth: number;
  bottomDockHeight: number;
  bottomTab: 'timeline' | 'console' | 'telemetry';

  vision: VisionSettings;
  showcaseActive: boolean;
  screenshotTrigger: number;
  captureFrameTrigger: number;
  capturedFrameUrl: string | null;

  setActiveModule: (mod: ModuleId) => void;
  setEnvironment: (env: EnvironmentPreset) => void;
  setRenderMode: (mode: RenderMode) => void;
  setCameraPreset: (preset: CameraPreset) => void;
  triggerCameraReset: () => void;
  setOrthographic: (ortho: boolean) => void;
  toggleFlag: (
    key: 'showGrid' | 'showGround' | 'showAxes' | 'showLabels' | 'showStability' | 'showColliders',
  ) => void;
  setFlag: (
    key: 'showGrid' | 'showGround' | 'showAxes' | 'showLabels' | 'showStability' | 'showColliders',
    val: boolean,
  ) => void;
  setQualityPreset: (preset: QualityPreset) => void;
  setDpr: (dpr: number) => void;
  setReducedMotion: (reduced: boolean) => void;
  setGraphicsCapabilities: (webgl: boolean, webgpu: boolean) => void;
  setGpuInfo: (info: GpuCapabilitiesInfo) => void;
  togglePanel: (panel: 'leftSidebarCollapsed' | 'rightInspectorCollapsed' | 'bottomDockCollapsed') => void;
  setPanelSize: (panel: 'rightInspectorWidth' | 'bottomDockHeight', val: number) => void;
  setBottomTab: (tab: 'timeline' | 'console' | 'telemetry') => void;
  setVision: (patch: Partial<VisionSettings>) => void;
  setShowcaseActive: (active: boolean) => void;
  requestScreenshot: () => void;
  requestFrameCapture: () => void;
  setCapturedFrameUrl: (url: string | null) => void;
}

const QUALITY_DPR: Record<QualityPreset, number> = {
  low: 0.85,
  medium: 1.0,
  high: 1.5,
  ultra: 2.0,
};

export const useUiStore = create<UiState>((set) => ({
  activeModule: 'overview',
  environment: 'dark_studio',
  renderMode: 'solid',
  cameraPreset: 'isometric',
  cameraResetNonce: 0,
  orthographic: false,
  showGrid: true,
  showGround: true,
  showAxes: true,
  showLabels: false,
  showStability: false,
  showColliders: false,

  qualityPreset: 'high',
  dpr: 1.5,
  reducedMotion: false,
  webglSupported: true,
  webgpuAvailable: false,
  gpuInfo: null,

  leftSidebarCollapsed: false,
  rightInspectorCollapsed: false,
  bottomDockCollapsed: false,
  rightInspectorWidth: 320,
  bottomDockHeight: 196,
  bottomTab: 'timeline',

  vision: {
    fov: 72,
    width: 480,
    height: 300,
    mode: 'rgb',
    showGroundTruthBoxes: true,
    showPixelCvBoxes: true,
    trackingTargetId: null,
  },
  showcaseActive: false,
  screenshotTrigger: 0,
  captureFrameTrigger: 0,
  capturedFrameUrl: null,

  setActiveModule: (mod) =>
    set((s) => ({
      activeModule: mod,
      showStability: mod === 'physics' ? true : s.showStability,
    })),

  setEnvironment: (env) => set({ environment: env }),
  setRenderMode: (mode) => set({ renderMode: mode }),
  setCameraPreset: (preset) => set((s) => ({ cameraPreset: preset, cameraResetNonce: s.cameraResetNonce + 1 })),
  triggerCameraReset: () => set((s) => ({ cameraPreset: 'isometric', cameraResetNonce: s.cameraResetNonce + 1 })),
  setOrthographic: (ortho) => set({ orthographic: ortho }),

  toggleFlag: (key) => set((s) => ({ [key]: !s[key] })),
  setFlag: (key, val) => set({ [key]: val }),

  setQualityPreset: (preset) => set({ qualityPreset: preset, dpr: QUALITY_DPR[preset] }),
  setDpr: (dpr) => set({ dpr: Math.max(0.5, Math.min(2.0, dpr)) }),
  setReducedMotion: (reduced) => set({ reducedMotion: reduced }),
  setGraphicsCapabilities: (webgl, webgpu) => set({ webglSupported: webgl, webgpuAvailable: webgpu }),
  setGpuInfo: (gpuInfo) => set({ gpuInfo }),

  togglePanel: (panel) => set((s) => ({ [panel]: !s[panel] })),
  setPanelSize: (panel, val) =>
    set({
      [panel]:
        panel === 'rightInspectorWidth'
          ? Math.max(260, Math.min(460, Math.round(val)))
          : Math.max(120, Math.min(340, Math.round(val))),
    }),
  setBottomTab: (tab) => set({ bottomTab: tab }),
  setVision: (patch) => set((s) => ({ vision: { ...s.vision, ...patch } })),
  setShowcaseActive: (active) => set({ showcaseActive: active }),
  requestScreenshot: () => set((s) => ({ screenshotTrigger: s.screenshotTrigger + 1 })),
  requestFrameCapture: () => set((s) => ({ captureFrameTrigger: s.captureFrameTrigger + 1 })),
  setCapturedFrameUrl: (url) => set({ capturedFrameUrl: url }),
}));
