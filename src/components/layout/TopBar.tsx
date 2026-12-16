import { useState } from 'react';
import {
  Activity,
  Film,
  Maximize2,
  OctagonAlert,
  Save,
  Settings,
  Check,
} from 'lucide-react';
import { useProjectStore } from '@/stores/useProjectStore';
import { useSimulationStore } from '@/stores/useSimulationStore';
import { useTelemetryStore } from '@/stores/useTelemetryStore';
import { useUiStore } from '@/stores/useUiStore';

export function TopBar() {
  const activeProjectName = useProjectStore((s) => s.activeProjectName);
  const saveCurrentProject = useProjectStore((s) => s.saveCurrentProject);
  const renameProject = useProjectStore((s) => s.renameProject);
  const activeProjectId = useProjectStore((s) => s.activeProjectId);

  const simulationMode = useSimulationStore((s) => s.simulationMode);
  const isPlaying = useSimulationStore((s) => s.isPlaying);
  const emergencyStopped = useSimulationStore((s) => s.emergencyStopped);
  const emergencyStop = useSimulationStore((s) => s.emergencyStop);
  const clearEmergencyStop = useSimulationStore((s) => s.clearEmergencyStop);
  const backendStatus = useSimulationStore((s) => s.backendStatus);

  const setActiveModule = useUiStore((s) => s.setActiveModule);
  const setShowcaseActive = useUiStore((s) => s.setShowcaseActive);
  const webgpuAvailable = useUiStore((s) => s.webgpuAvailable);

  const latest = useTelemetryStore((s) => s.latest);
  const [editingName, setEditingName] = useState(false);
  const [nameDraft, setNameDraft] = useState(activeProjectName);
  const [justSaved, setJustSaved] = useState(false);

  const handleSave = async () => {
    await saveCurrentProject();
    setJustSaved(true);
    setTimeout(() => setJustSaved(false), 1600);
  };

  return (
    <header className="flex h-11 shrink-0 items-center justify-between border-b border-[#292F36] bg-[#111418] px-3">
      {/* Left: Brand & Project */}
      <div className="flex items-center gap-3 min-w-0">
        <div className="flex items-center gap-2 shrink-0">
          <svg
            width="22"
            height="22"
            viewBox="0 0 24 24"
            fill="none"
            aria-hidden="true"
            className="text-[#76E34D]"
          >
            <path
              d="M12 2L21 7V17L12 22L3 17V7L12 2Z"
              stroke="currentColor"
              strokeWidth="1.6"
            />
            <path d="M12 6L17 16H14.4L12 10.8L9.6 16H7L12 6Z" fill="currentColor" />
          </svg>
          <div className="leading-tight">
            <div className="flex items-center gap-1.5">
              <span className="text-xs font-bold tracking-[0.06em] text-[#F2F4F5]">
                AURA ROBOTICS
              </span>
              <span className="rounded border border-[#292F36] bg-[#171B20] px-1.5 py-0.2 font-mono text-[10px] text-[#76E34D]">
                MK-02
              </span>
            </div>
          </div>
        </div>

        <span className="hidden md:inline text-[#292F36]">/</span>

        {/* Active Project Name */}
        <div className="hidden sm:flex items-center gap-1.5 min-w-0">
          {editingName ? (
            <form
              onSubmit={(e) => {
                e.preventDefault();
                renameProject(activeProjectId, nameDraft);
                setEditingName(false);
              }}
              className="flex items-center gap-1"
            >
              <input
                type="text"
                value={nameDraft}
                onChange={(e) => setNameDraft(e.target.value)}
                onBlur={() => {
                  renameProject(activeProjectId, nameDraft);
                  setEditingName(false);
                }}
                autoFocus
                className="w-44 rounded border border-[#76E34D] bg-[#090B0D] px-2 py-0.5 text-xs text-[#F2F4F5]"
              />
            </form>
          ) : (
            <button
              type="button"
              onClick={() => {
                setNameDraft(activeProjectName);
                setEditingName(true);
              }}
              title="Click to rename project"
              className="truncate max-w-[200px] rounded px-1.5 py-0.5 text-xs text-[#929BA5] hover:bg-[#171B20] hover:text-[#F2F4F5]"
            >
              {activeProjectName}
            </button>
          )}
        </div>
      </div>

      {/* Center: Simulation & Measured Rendering Telemetry */}
      <div className="hidden lg:flex items-center gap-3 font-mono text-[11px]">
        <div className="flex items-center gap-1.5 rounded border border-[#292F36] bg-[#171B20] px-2.5 py-0.5">
          <span
            className={`h-1.5 w-1.5 rounded-full ${
              emergencyStopped
                ? 'bg-[#EF5350]'
                : isPlaying
                  ? 'bg-[#76E34D]'
                  : 'bg-[#F5B942]'
            }`}
          />
          <span className="text-[#F2F4F5]">
            {emergencyStopped
              ? 'E-STOP ACTIVE'
              : `${simulationMode.toUpperCase()} · ${isPlaying ? 'RUNNING' : 'PAUSED'}`}
          </span>
        </div>

        <div className="flex items-center gap-2 text-[#929BA5]">
          <Activity className="h-3.5 w-3.5 text-[#76E34D]" />
          <span>
            {latest
              ? `${latest.fps < 10 ? latest.fps.toFixed(1) : latest.fps.toFixed(0)} FPS`
              : '-- FPS'}
          </span>
          <span className="text-[#292F36]">|</span>
          <span>{latest ? `${latest.physicsHz.toFixed(0)} Hz` : '-- Hz'}</span>
          <span className="text-[#292F36]">|</span>
          <span title={webgpuAvailable ? 'WebGPU API detected; Three.js WebGL2 active' : 'WebGL2 Renderer'}>
            WebGL2
          </span>
          <span className="text-[#292F36]">|</span>
          <span className={backendStatus === 'connected' ? 'text-[#76E34D]' : 'text-[#929BA5]'}>
            {backendStatus === 'connected' ? 'MUJOCO WS' : 'LOCAL SIM'}
          </span>
        </div>
      </div>

      {/* Right: Save, E-Stop, Settings, Fullscreen */}
      <div className="flex items-center gap-1.5">
        {emergencyStopped ? (
          <button
            type="button"
            onClick={clearEmergencyStop}
            className="flex items-center gap-1 rounded border border-[#F5B942] bg-[#F5B942]/15 px-2.5 py-1 text-[11px] font-semibold text-[#F5B942] hover:bg-[#F5B942]/25"
            title="Clear Emergency Stop"
          >
            RELEASE E-STOP
          </button>
        ) : (
          <button
            type="button"
            onClick={emergencyStop}
            className="flex items-center gap-1 rounded border border-[#EF5350]/70 bg-[#EF5350]/15 px-2.5 py-1 text-[11px] font-semibold text-[#EF5350] hover:bg-[#EF5350]/25"
            title="Emergency Stop Simulation"
            data-testid="topbar-estop"
          >
            <OctagonAlert className="h-3.5 w-3.5" />
            <span className="hidden sm:inline">E-STOP</span>
          </button>
        )}

        <button
          type="button"
          onClick={() => setShowcaseActive(true)}
          data-testid="topbar-showcase-btn"
          className="hidden sm:inline-flex items-center gap-1 rounded border border-[#76E34D]/50 bg-[#76E34D]/12 px-2.5 py-1 text-[11px] font-medium text-[#76E34D] hover:bg-[#76E34D]/22"
          title="Launch Fullscreen Cinematic Showcase Mode"
        >
          <Film className="h-3.5 w-3.5" />
          <span>Showcase</span>
        </button>

        <button
          type="button"
          onClick={handleSave}
          data-testid="topbar-save-project"
          className="flex items-center gap-1.5 rounded border border-[#292F36] bg-[#171B20] px-2.5 py-1 text-[11px] text-[#F2F4F5] hover:border-[#76E34D]/60"
          title="Save Project to IndexedDB"
        >
          {justSaved ? (
            <Check className="h-3.5 w-3.5 text-[#76E34D]" />
          ) : (
            <Save className="h-3.5 w-3.5 text-[#76E34D]" />
          )}
          <span className="hidden sm:inline">{justSaved ? 'Saved' : 'Save'}</span>
        </button>

        <button
          type="button"
          onClick={() => setActiveModule('settings')}
          className="rounded border border-[#292F36] bg-[#171B20] p-1.5 text-[#929BA5] hover:text-[#F2F4F5]"
          title="Settings & Project Manager"
          aria-label="Settings"
        >
          <Settings className="h-3.5 w-3.5" />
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
          className="hidden sm:inline-flex rounded border border-[#292F36] bg-[#171B20] p-1.5 text-[#929BA5] hover:text-[#F2F4F5]"
          title="Toggle Fullscreen"
          aria-label="Toggle Fullscreen"
        >
          <Maximize2 className="h-3.5 w-3.5" />
        </button>
      </div>
    </header>
  );
}
