import { Suspense, useEffect, useRef, useState } from 'react';
import { Canvas, useFrame, useThree } from '@react-three/fiber';
import { Physics, useRapier } from '@react-three/rapier';
import * as THREE from 'three';
import {
  Axis3D,
  Camera,
  Crosshair,
  Eye,
  Grid,
  Layers,
  Maximize2,
  RotateCcw,
  ShieldAlert,
} from 'lucide-react';
import { EnvironmentRig } from '@/components/viewport/EnvironmentRig';
import { CameraRig } from '@/components/viewport/CameraRig';
import { AuraRobotModel } from '@/components/viewport/AuraRobotModel';
import { DynamicPhysicsRobot } from '@/components/viewport/DynamicPhysicsRobot';
import { PlaygroundObjectsLayer } from '@/components/viewport/PlaygroundObjectsLayer';
import { StabilityOverlay } from '@/components/viewport/StabilityOverlay';
import { NavigationPathOverlay } from '@/components/viewport/NavigationPathOverlay';
import { IkTargetGizmo } from '@/components/viewport/IkTargetGizmo';
import { liveFrameState } from '@/robotics/model/liveFrameState';
import { useRobotStore } from '@/stores/useRobotStore';
import { useUiStore } from '@/stores/useUiStore';
import { useSimulationStore } from '@/stores/useSimulationStore';
import { useTelemetryStore } from '@/stores/useTelemetryStore';
import type { CameraPreset, RenderMode } from '@/types/robotics';

function checkWebGL2Support(): boolean {
  try {
    const canvas = document.createElement('canvas');
    const gl2 = canvas.getContext('webgl2');
    if (gl2) return true;
    const gl1 = canvas.getContext('webgl') || canvas.getContext('experimental-webgl');
    return Boolean(gl1);
  } catch {
    return false;
  }
}

const FIXED_PHYSICS_DT = 1 / 60;

function ViewportResizeSync() {
  const { gl, size, setSize } = useThree();
  useEffect(() => {
    const parent = gl.domElement.parentElement;
    if (!parent || typeof ResizeObserver === 'undefined') return;
    const sync = () => {
      const pw = parent.clientWidth;
      const ph = parent.clientHeight;
      if (pw > 0 && ph > 0 && (Math.abs(pw - size.width) > 2 || Math.abs(ph - size.height) > 2)) {
        setSize(pw, ph);
      }
    };
    sync();
    const ro = new ResizeObserver(sync);
    ro.observe(parent);
    return () => ro.disconnect();
  }, [gl, size.width, size.height, setSize]);
  return null;
}

function PhysicsManualStepper() {
  const { step } = useRapier();
  const stepRequestCount = useSimulationStore((s) => s.stepRequestCount);
  const isPlaying = useSimulationStore((s) => s.isPlaying);
  const emergencyStopped = useSimulationStore((s) => s.emergencyStopped);
  const simSpeed = useSimulationStore((s) => s.physicsConfig.simSpeed);
  const accRef = useRef(0);

  useFrame((_, rawDelta) => {
    if (!isPlaying || emergencyStopped) {
      accRef.current = 0;
      return;
    }
    const clampedDelta = Math.min(rawDelta, 0.1);
    accRef.current = Math.min(FIXED_PHYSICS_DT * 6, accRef.current + clampedDelta * simSpeed);
    while (accRef.current >= FIXED_PHYSICS_DT) {
      step(FIXED_PHYSICS_DT);
      liveFrameState.rapierStepCount += 1;
      accRef.current -= FIXED_PHYSICS_DT;
    }
  });

  useEffect(() => {
    if (!isPlaying && !emergencyStopped && stepRequestCount > 0) {
      step(FIXED_PHYSICS_DT);
      liveFrameState.rapierStepCount += 1;
    }
  }, [stepRequestCount, isPlaying, emergencyStopped, step]);

  return null;
}

const CAMERA_PRESETS: { id: CameraPreset; label: string }[] = [
  { id: 'isometric', label: 'ISO' },
  { id: 'front', label: 'FRONT' },
  { id: 'back', label: 'BACK' },
  { id: 'left', label: 'LEFT' },
  { id: 'right', label: 'RIGHT' },
  { id: 'top', label: 'TOP' },
];

const RENDER_MODES: { id: RenderMode; label: string }[] = [
  { id: 'solid', label: 'Solid' },
  { id: 'wireframe', label: 'Wire' },
  { id: 'xray', label: 'X-Ray' },
  { id: 'skeleton', label: 'Skel' },
];

export function RobotViewport() {
  const environment = useUiStore((s) => s.environment);
  const renderMode = useUiStore((s) => s.renderMode);
  const cameraPreset = useUiStore((s) => s.cameraPreset);
  const orthographic = useUiStore((s) => s.orthographic);
  const showGrid = useUiStore((s) => s.showGrid);
  const showGround = useUiStore((s) => s.showGround);
  const showAxes = useUiStore((s) => s.showAxes);
  const showLabels = useUiStore((s) => s.showLabels);
  const showStability = useUiStore((s) => s.showStability);
  const qualityPreset = useUiStore((s) => s.qualityPreset);
  const showcaseActive = useUiStore((s) => s.showcaseActive);
  const dpr = useUiStore((s) => s.dpr);
  const webglSupported = useUiStore((s) => s.webglSupported);

  const setRenderMode = useUiStore((s) => s.setRenderMode);
  const setCameraPreset = useUiStore((s) => s.setCameraPreset);
  const triggerCameraReset = useUiStore((s) => s.triggerCameraReset);
  const setOrthographic = useUiStore((s) => s.setOrthographic);
  const toggleFlag = useUiStore((s) => s.toggleFlag);
  const requestScreenshot = useUiStore((s) => s.requestScreenshot);
  const setGraphicsCapabilities = useUiStore((s) => s.setGraphicsCapabilities);
  const setGpuInfo = useUiStore((s) => s.setGpuInfo);
  const ikEnabled = useRobotStore((s) => s.ik.enabled);
  const setIkConfig = useRobotStore((s) => s.setIkConfig);

  const simulationMode = useSimulationStore((s) => s.simulationMode);
  const backendStatus = useSimulationStore((s) => s.backendStatus);
  const emergencyStopped = useSimulationStore((s) => s.emergencyStopped);
  const physicsConfig = useSimulationStore((s) => s.physicsConfig);
  const physicsResetNonce = useSimulationStore((s) => s.physicsResetNonce);

  const latestTelemetry = useTelemetryStore((s) => s.latest);
  const [contextLost, setContextLost] = useState(false);

  useEffect(() => {
    const glOk = checkWebGL2Support();
    const gpuOk = typeof navigator !== 'undefined' && 'gpu' in navigator;
    setGraphicsCapabilities(glOk, gpuOk);
  }, [setGraphicsCapabilities]);

  return (
    <div
      className="relative flex-1 h-full w-full overflow-hidden bg-[#090B0D] select-none"
      data-testid="robot-viewport"
    >
      {!webglSupported || contextLost ? (
        <div
          className="flex h-full w-full flex-col items-center justify-center gap-3 bg-[#090B0D] p-6 text-center"
          data-testid="webgl-fallback"
        >
          <ShieldAlert className="h-10 w-10 text-[#F5B942]" />
          <h2 className="text-base font-semibold text-[#F2F4F5]">
            WebGL 2 Context Unavailable — Safe Engineering Fallback Active
          </h2>
          <p className="max-w-md text-xs text-[#929BA5]">
            Hardware or browser WebGL rendering could not be initialized. Joint kinematics,
            motion planning, mission validation, training trials, and project export remain
            functional in headless numeric mode.
          </p>
        </div>
      ) : (
        <Canvas
          shadows={qualityPreset === 'low' ? false : qualityPreset === 'medium' ? true : 'soft'}
          dpr={dpr}
          gl={{
            antialias: qualityPreset !== 'low',
            preserveDrawingBuffer: true,
            toneMapping: THREE.ACESFilmicToneMapping,
            toneMappingExposure: qualityPreset === 'ultra' ? 1.14 : 1.12,
            powerPreference: 'high-performance',
          }}
          onCreated={({ gl }) => {
            const ctx = gl.getContext();
            let renderer = 'WebGL2 Rasterizer';
            let vendor = 'Unknown';
            try {
              const dbg = ctx.getExtension('WEBGL_debug_renderer_info');
              if (dbg) {
                renderer = String(ctx.getParameter(dbg.UNMASKED_RENDERER_WEBGL) ?? renderer);
                vendor = String(ctx.getParameter(dbg.UNMASKED_VENDOR_WEBGL) ?? vendor);
              }
            } catch {
              // Ignore browser extension restriction
            }
            const lowTier = /swiftshader|llvmpipe|software|microsoft basic/i.test(renderer);
            const dedicated = /nvidia|rtx|gtx|radeon rx|arc/i.test(renderer);
            const hardwareTier = lowTier ? 'software' : dedicated ? 'dedicated' : 'integrated';
            const recommendedPreset = lowTier ? 'medium' : dedicated ? 'ultra' : 'high';
            setGpuInfo({
              renderer,
              vendor,
              maxTextureSize: gl.capabilities.maxTextureSize,
              maxSamples: gl.capabilities.maxSamples ?? 0,
              hardwareTier,
              recommendedPreset,
            });
            if (lowTier && useUiStore.getState().qualityPreset === 'high') {
              useUiStore.getState().setQualityPreset('medium');
            }
            gl.domElement.addEventListener('webglcontextlost', (e) => {
              e.preventDefault();
              setContextLost(true);
            });
          }}
        >
          <CameraRig />
          <ViewportResizeSync />
          <EnvironmentRig
            preset={environment}
            quality={qualityPreset}
            showGround={showGround}
            showGrid={showGrid}
            showAxes={showAxes}
          />

          <Suspense fallback={null}>
            <Physics
              key={`physics_${simulationMode}_${physicsResetNonce}`}
              gravity={[0, physicsConfig.gravity, 0]}
              timeStep={FIXED_PHYSICS_DT}
              numSolverIterations={10}
              numInternalPgsIterations={4}
              paused
            >
              <PhysicsManualStepper />
              {simulationMode === 'dynamic' && backendStatus !== 'connected' && <DynamicPhysicsRobot />}
              <PlaygroundObjectsLayer />
            </Physics>

            <AuraRobotModel />
            <StabilityOverlay visible={showStability} />
            <NavigationPathOverlay />
            <IkTargetGizmo />
          </Suspense>
        </Canvas>
      )}

      {/* Non-intrusive GLB / Draco loading badge until first telemetry frame arrives */}
      {webglSupported && !contextLost && !latestTelemetry && (
        <div
          data-testid="viewport-loading"
          className="pointer-events-none absolute inset-0 flex items-center justify-center"
        >
          <div className="rounded border border-[#292F36] bg-[#111418]/92 px-3.5 py-2 font-mono text-[11px] text-[#76E34D] shadow-lg">
            Loading AURA MK-02 CAD & Rapier Physics...
          </div>
        </div>
      )}

      {/* Top Viewport HUD Row (Status Badge + Camera/Render Toolbar) */}
      {!showcaseActive && (
        <div className="pointer-events-none absolute top-2.5 inset-x-2.5 flex flex-wrap items-start justify-between gap-2">
        <div className="flex flex-wrap items-center gap-1.5">
        <div className="pointer-events-auto flex items-center gap-1.5 rounded border border-[#292F36] bg-[#111418]/92 px-2.5 py-1 text-[11px]">
          <span
            className={`h-2 w-2 rounded-full ${
              emergencyStopped
                ? 'bg-[#EF5350]'
                : simulationMode === 'dynamic'
                  ? 'bg-[#F5B942]'
                  : 'bg-[#76E34D]'
            }`}
          />
          <span className="font-semibold tracking-wide text-[#F2F4F5]">AURA MK-02</span>
          <span className="text-[#292F36]">|</span>
          <span className="font-mono text-[#929BA5]">
            {emergencyStopped
              ? 'E-STOP'
              : simulationMode === 'dynamic'
                ? 'DYNAMIC PHYSICS'
                : 'KINEMATIC'}
          </span>
        </div>

        {latestTelemetry && (
          <div className="hidden 2xl:flex items-center gap-2 rounded border border-[#292F36] bg-[#111418]/90 px-2.5 py-1 font-mono text-[11px] text-[#929BA5]">
            <span>
              COM [{latestTelemetry.comX.toFixed(2)}, {latestTelemetry.comY.toFixed(2)},{' '}
              {latestTelemetry.comZ.toFixed(2)}]m
            </span>
            <span className="text-[#292F36]">|</span>
            <span className={latestTelemetry.staticallyStable ? 'text-[#76E34D]' : 'text-[#EF5350]'}>
              {latestTelemetry.staticallyStable ? 'STATICALLY STABLE' : 'COM OUTSIDE POLYGON'}
            </span>
          </div>
        )}
      </div>

      {/* Top-Right Compact Viewport Toolbar */}
      <div className="pointer-events-auto flex flex-wrap items-center justify-end gap-1">
        {/* Camera Presets */}
        <div className="flex items-center rounded border border-[#292F36] bg-[#111418]/92 p-0.5">
          {CAMERA_PRESETS.map((cp) => (
            <button
              key={cp.id}
              type="button"
              onClick={() => setCameraPreset(cp.id)}
              className={`rounded px-1.5 py-0.5 font-mono text-[10px] transition-colors ${
                cameraPreset === cp.id
                  ? 'bg-[#76E34D] text-[#090B0D] font-semibold'
                  : 'text-[#929BA5] hover:text-[#F2F4F5]'
              }`}
              title={`Camera ${cp.label} view`}
            >
              {cp.label}
            </button>
          ))}
          <button
            type="button"
            onClick={() => setOrthographic(!orthographic)}
            className={`ml-0.5 rounded px-1.5 py-0.5 font-mono text-[10px] ${
              orthographic
                ? 'bg-[#292F36] text-[#76E34D]'
                : 'text-[#929BA5] hover:text-[#F2F4F5]'
            }`}
            title="Toggle Orthographic / Perspective projection"
          >
            {orthographic ? 'ORTHO' : 'PERSP'}
          </button>
          <button
            type="button"
            onClick={triggerCameraReset}
            className="ml-0.5 rounded p-1 text-[#929BA5] hover:bg-[#171B20] hover:text-[#F2F4F5]"
            title="Reset Camera"
            aria-label="Reset Camera"
          >
            <RotateCcw className="h-3.5 w-3.5" />
          </button>
        </div>

        {/* Render Modes */}
        <div className="hidden md:flex items-center rounded border border-[#292F36] bg-[#111418]/92 p-0.5">
          {RENDER_MODES.map((rm) => (
            <button
              key={rm.id}
              type="button"
              onClick={() => setRenderMode(rm.id)}
              className={`rounded px-1.5 py-0.5 text-[10px] transition-colors ${
                renderMode === rm.id
                  ? 'bg-[#292F36] text-[#76E34D] font-medium'
                  : 'text-[#929BA5] hover:text-[#F2F4F5]'
              }`}
            >
              {rm.label}
            </button>
          ))}
        </div>

        {/* Viewport Overlays & Screenshot */}
        <div className="flex items-center gap-0.5 rounded border border-[#292F36] bg-[#111418]/92 p-0.5">
          <button
            type="button"
            onClick={() => toggleFlag('showGrid')}
            className={`rounded p-1 ${showGrid ? 'text-[#76E34D]' : 'text-[#929BA5]'} hover:bg-[#171B20]`}
            title="Toggle Grid"
            aria-label="Toggle Grid"
          >
            <Grid className="h-3.5 w-3.5" />
          </button>
          <button
            type="button"
            onClick={() => toggleFlag('showAxes')}
            className={`rounded p-1 ${showAxes ? 'text-[#76E34D]' : 'text-[#929BA5]'} hover:bg-[#171B20]`}
            title="Toggle World Axes"
            aria-label="Toggle World Axes"
          >
            <Axis3D className="h-3.5 w-3.5" />
          </button>
          <button
            type="button"
            onClick={() => toggleFlag('showStability')}
            className={`rounded p-1 ${showStability ? 'text-[#76E34D]' : 'text-[#929BA5]'} hover:bg-[#171B20]`}
            title="Toggle COM & Support Polygon"
            aria-label="Toggle COM & Support Polygon"
          >
            <Layers className="h-3.5 w-3.5" />
          </button>
          <button
            type="button"
            onClick={() => toggleFlag('showLabels')}
            className={`rounded p-1 ${showLabels ? 'text-[#76E34D]' : 'text-[#929BA5]'} hover:bg-[#171B20]`}
            title="Toggle Component Labels"
            aria-label="Toggle Component Labels"
          >
            <Eye className="h-3.5 w-3.5" />
          </button>
          <button
            type="button"
            onClick={() => setIkConfig({ enabled: !ikEnabled })}
            className={`rounded p-1 ${ikEnabled ? 'text-[#76E34D]' : 'text-[#929BA5]'} hover:bg-[#171B20]`}
            title="Toggle 3D IK Target Gizmo"
            aria-label="Toggle 3D IK Gizmo"
          >
            <Crosshair className="h-3.5 w-3.5" />
          </button>
          <button
            type="button"
            onClick={requestScreenshot}
            className="rounded p-1 text-[#929BA5] hover:bg-[#171B20] hover:text-[#F2F4F5]"
            title="Export Viewport Screenshot (PNG)"
            aria-label="Export Viewport Screenshot"
          >
            <Camera className="h-3.5 w-3.5" />
          </button>
          <button
            type="button"
            onClick={() => {
              if (!document.fullscreenElement) {
                document.documentElement.requestFullscreen?.().catch(() => {});
              } else {
                document.exitFullscreen?.().catch(() => {});
              }
            }}
            className="rounded p-1 text-[#929BA5] hover:bg-[#171B20] hover:text-[#F2F4F5]"
            title="Toggle Fullscreen"
            aria-label="Toggle Fullscreen"
          >
            <Maximize2 className="h-3.5 w-3.5" />
          </button>
        </div>
      </div>
      </div>
      )}

      {/* Bottom-Left Foot Contact Telemetry Strip */}
      {latestTelemetry && !showcaseActive && (
        <div className="pointer-events-none absolute bottom-2.5 left-2.5 hidden md:flex items-center gap-2 rounded border border-[#292F36] bg-[#111418]/90 px-2.5 py-1 font-mono text-[10px] text-[#929BA5]">
          <span>
            L-FOOT:{' '}
            <strong className={latestTelemetry.leftFootContact ? 'text-[#76E34D]' : 'text-[#F5B942]'}>
              {latestTelemetry.leftFootContact ? 'CONTACT' : 'LIFTED'}
            </strong>
          </span>
          <span className="text-[#292F36]">|</span>
          <span>
            R-FOOT:{' '}
            <strong className={latestTelemetry.rightFootContact ? 'text-[#76E34D]' : 'text-[#F5B942]'}>
              {latestTelemetry.rightFootContact ? 'CONTACT' : 'LIFTED'}
            </strong>
          </span>
          <span className="text-[#292F36]">|</span>
          <span>
            R-HAND: [{latestTelemetry.rightHandX.toFixed(2)}, {latestTelemetry.rightHandY.toFixed(2)},{' '}
            {latestTelemetry.rightHandZ.toFixed(2)}]m
          </span>
        </div>
      )}
    </div>
  );
}
