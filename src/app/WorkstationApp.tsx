import { Suspense, lazy, useEffect, useState } from 'react';
import { PanelLeftClose, PanelLeftOpen } from 'lucide-react';
import { TopBar } from '@/components/layout/TopBar';
import { LeftSidebar } from '@/components/layout/LeftSidebar';
import { WORKSTATION_MODULES } from '@/app/moduleRegistry';
import { RightInspector } from '@/components/inspector/RightInspector';
import { BottomDock } from '@/components/layout/BottomDock';
import { RobotViewport } from '@/components/viewport/RobotViewport';
import { ShowcaseController } from '@/modules/showcase/ShowcaseController';
import { useUiStore } from '@/stores/useUiStore';
import { useProjectStore } from '@/stores/useProjectStore';
import { useRobotStore } from '@/stores/useRobotStore';
import { useSimulationStore } from '@/stores/useSimulationStore';
import { useTelemetryStore } from '@/stores/useTelemetryStore';
import { backendBridge } from '@/services/backendBridge';
import { liveFrameState, liveObjectPositions } from '@/robotics/model/liveFrameState';
import type { ModuleId } from '@/types/robotics';

const OverviewModule = lazy(() =>
  import('@/modules/overview/OverviewModule').then((m) => ({ default: m.OverviewModule })),
);
const RobotStudioModule = lazy(() =>
  import('@/modules/studio/RobotStudioModule').then((m) => ({ default: m.RobotStudioModule })),
);
const AnatomyLabModule = lazy(() =>
  import('@/modules/anatomy/AnatomyLabModule').then((m) => ({ default: m.AnatomyLabModule })),
);
const MotionLabModule = lazy(() =>
  import('@/modules/motion/MotionLabModule').then((m) => ({ default: m.MotionLabModule })),
);
const PhysicsLabModule = lazy(() =>
  import('@/modules/physics/PhysicsLabModule').then((m) => ({ default: m.PhysicsLabModule })),
);
const VisionLabModule = lazy(() =>
  import('@/modules/vision/VisionLabModule').then((m) => ({ default: m.VisionLabModule })),
);
const MissionControlModule = lazy(() =>
  import('@/modules/mission-control/MissionControlModule').then((m) => ({
    default: m.MissionControlModule,
  })),
);
const TrainingLabModule = lazy(() =>
  import('@/modules/training/TrainingLabModule').then((m) => ({ default: m.TrainingLabModule })),
);
const TelemetryModule = lazy(() =>
  import('@/modules/telemetry/TelemetryModule').then((m) => ({ default: m.TelemetryModule })),
);
const SettingsModule = lazy(() =>
  import('@/modules/settings/SettingsModule').then((m) => ({ default: m.SettingsModule })),
);

function renderActiveModule(activeModule: ModuleId) {
  switch (activeModule) {
    case 'overview':
      return <OverviewModule />;
    case 'studio':
      return <RobotStudioModule />;
    case 'anatomy':
      return <AnatomyLabModule />;
    case 'motion':
      return <MotionLabModule />;
    case 'physics':
      return <PhysicsLabModule />;
    case 'vision':
      return <VisionLabModule />;
    case 'mission-control':
      return <MissionControlModule />;
    case 'training':
      return <TrainingLabModule />;
    case 'telemetry':
      return <TelemetryModule />;
    case 'settings':
      return <SettingsModule />;
  }
}

export function WorkstationApp() {
  const activeModule = useUiStore((s) => s.activeModule);
  const setActiveModule = useUiStore((s) => s.setActiveModule);
  const showcaseActive = useUiStore((s) => s.showcaseActive);
  const reducedMotion = useUiStore((s) => s.reducedMotion);
  const setReducedMotion = useUiStore((s) => s.setReducedMotion);
  const initProjects = useProjectStore((s) => s.initProjects);

  const [modulePanelOpen, setModulePanelOpen] = useState(true);
  const [isDesktop, setIsDesktop] = useState(() =>
    typeof window !== 'undefined' ? window.matchMedia('(min-width: 1024px)').matches : true,
  );

  useEffect(() => {
    void initProjects();
  }, [initProjects]);

  // Persistent optional Python/MuJoCo WebSocket bridge lifecycle (stays active across all module tabs)
  useEffect(() => {
    const unsubStatus = backendBridge.subscribeStatus((status, detail) => {
      useSimulationStore.getState().setBackendStatus(status, detail);
      if (status === 'connected') {
        liveFrameState.backendState.active = true;
        useSimulationStore.getState().setClipPlaying(false);
        backendBridge.sendControlTargets(useRobotStore.getState().targetAngles);
        useTelemetryStore.getState().logEvent('success', 'BACKEND', `Connected to ${detail ?? 'WebSocket sim'}.`);
      } else {
        liveFrameState.backendState.active = false;
      }
    });
    const unsubState = backendBridge.subscribeState((msg) => {
      liveFrameState.backendState = {
        active: true,
        engine: msg.engine,
        simTime: msg.simTime,
        physicsHz: msg.physicsHz,
        angles: msg.angles,
        velocities: msg.velocities ?? {},
        torques: msg.torques ?? {},
        footContacts: msg.footContacts,
        footForcesN: msg.footForcesN,
        comWorld: msg.comWorld,
        rootPosition: msg.rootPosition,
        rootQuaternion: msg.rootQuaternion,
        cubePosition: msg.cubePosition,
        fallDetected: msg.fallDetected,
      };
      liveFrameState.physicsHz = msg.physicsHz;
      if (msg.cubePosition) {
        liveObjectPositions['obj_red_cube'] = msg.cubePosition;
      }
      if (typeof msg.fallDetected === 'boolean') {
        liveFrameState.dynamicFallDetected = msg.fallDetected;
      }
      if (useSimulationStore.getState().backendEngine !== 'mujoco_ws' && msg.engine) {
        useSimulationStore.getState().setBackendEngine('mujoco_ws');
      }
    });
    const unsubTargetStream = useRobotStore.subscribe((state, prev) => {
      if (
        state.targetAngles !== prev.targetAngles &&
        useSimulationStore.getState().backendStatus === 'connected'
      ) {
        backendBridge.sendControlTargets(state.targetAngles);
      }
    });
    return () => {
      unsubStatus();
      unsubState();
      unsubTargetStream();
    };
  }, []);

  useEffect(() => {
    const mq = window.matchMedia?.('(min-width: 1024px)');
    if (!mq) return;
    const onChange = (e: MediaQueryListEvent) => setIsDesktop(e.matches);
    mq.addEventListener('change', onChange);
    return () => mq.removeEventListener('change', onChange);
  }, []);

  useEffect(() => {
    const mq = window.matchMedia?.('(prefers-reduced-motion: reduce)');
    if (mq?.matches) {
      setReducedMotion(true);
    }
  }, [setReducedMotion]);

  // Global keyboard shortcuts
  useEffect(() => {
    const onKeyDown = (e: KeyboardEvent) => {
      const tag = (e.target as HTMLElement)?.tagName;
      if (tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT') return;

      if (e.code === 'Space') {
        e.preventDefault();
        useSimulationStore.getState().togglePlay();
      } else if (e.key === 'r' || e.key === 'R') {
        useUiStore.getState().triggerCameraReset();
      }
    };
    window.addEventListener('keydown', onKeyDown);
    return () => window.removeEventListener('keydown', onKeyDown);
  }, []);

  const currentModInfo = WORKSTATION_MODULES.find((m) => m.id === activeModule);
  const widerPanel = activeModule === 'telemetry' || activeModule === 'training';

  return (
    <div
      className={`flex h-screen w-screen flex-col overflow-hidden bg-[#090B0D] text-[#F2F4F5] ${
        reducedMotion ? 'reduce-motion' : ''
      }`}
    >
      {!showcaseActive && <TopBar />}
      <ShowcaseController />

      {/* Mobile / Tablet Compact Module Strip (< lg) */}
      {!showcaseActive && (
        <div className="flex lg:hidden items-center gap-1 overflow-x-auto border-b border-[#292F36] bg-[#111418] px-2 py-1.5 shrink-0">
          {WORKSTATION_MODULES.map((m) => {
            const active = activeModule === m.id;
            return (
              <button
                key={m.id}
                type="button"
                onClick={() => setActiveModule(m.id)}
                className={`shrink-0 rounded px-2.5 py-1 text-[11px] ${
                  active
                    ? 'bg-[#76E34D] text-[#090B0D] font-semibold'
                    : 'bg-[#171B20] text-[#929BA5]'
                }`}
              >
                {m.shortLabel}
              </button>
            );
          })}
        </div>
      )}

      {/* Main Workspace Area */}
      <div className="flex flex-1 flex-col lg:flex-row min-h-0 overflow-hidden">
        {!showcaseActive && <LeftSidebar />}

        {/* Desktop Active Module Panel */}
        {!showcaseActive &&
          isDesktop &&
          (modulePanelOpen ? (
            <section
              aria-label="Active Module Workbench"
              className={`flex shrink-0 flex-col border-r border-[#292F36] bg-[#111418] ${
                widerPanel ? 'w-[376px]' : 'w-[324px]'
              }`}
            >
              <div className="flex items-center justify-between border-b border-[#292F36] px-3 py-2">
                <span className="font-mono text-[10px] font-semibold tracking-[0.08em] uppercase text-[#F2F4F5]">
                  {currentModInfo?.label ?? 'Workbench'}
                </span>
                <button
                  type="button"
                  onClick={() => setModulePanelOpen(false)}
                  className="rounded p-1 text-[#929BA5] hover:bg-[#171B20] hover:text-[#F2F4F5]"
                  title="Collapse Module Panel"
                  aria-label="Collapse Module Panel"
                >
                  <PanelLeftClose className="h-3.5 w-3.5" />
                </button>
              </div>
              <div className="flex-1 overflow-y-auto p-2.5">
                <Suspense
                  fallback={
                    <div className="p-4 font-mono text-xs text-[#929BA5]">Loading module...</div>
                  }
                >
                  {renderActiveModule(activeModule)}
                </Suspense>
              </div>
            </section>
          ) : (
            <div className="flex shrink-0 flex-col items-center border-r border-[#292F36] bg-[#111418] py-2 w-9">
              <button
                type="button"
                onClick={() => setModulePanelOpen(true)}
                className="rounded p-1 text-[#929BA5] hover:bg-[#171B20] hover:text-[#F2F4F5]"
                title="Expand Module Panel"
                aria-label="Expand Module Panel"
              >
                <PanelLeftOpen className="h-3.5 w-3.5" />
              </button>
            </div>
          ))}

        {/* Center Column: Dominant 3D Viewport + Bottom Timeline/Console Dock */}
        <main className="flex flex-1 flex-col min-w-0 min-h-0">
          <div className="relative flex-1 min-h-[240px]">
            <RobotViewport />
          </div>
          {!showcaseActive && <BottomDock />}
        </main>

        {!showcaseActive && <RightInspector />}

        {/* Mobile / Tablet Bottom Control Drawer (< lg) */}
        {!showcaseActive && !isDesktop && (
          <section
            aria-label="Mobile Controls"
            className="flex h-[44%] shrink-0 flex-col border-t border-[#292F36] bg-[#111418] overflow-hidden"
          >
            <div className="flex items-center justify-between border-b border-[#292F36] px-3 py-1.5">
              <span className="font-mono text-[10px] uppercase tracking-[0.08em] text-[#76E34D]">
                {currentModInfo?.label}
              </span>
            </div>
            <div className="flex-1 overflow-y-auto p-2.5">
              <Suspense
                fallback={
                  <div className="p-3 font-mono text-xs text-[#929BA5]">Loading module...</div>
                }
              >
                {renderActiveModule(activeModule)}
              </Suspense>
            </div>
          </section>
        )}
      </div>
    </div>
  );
}
