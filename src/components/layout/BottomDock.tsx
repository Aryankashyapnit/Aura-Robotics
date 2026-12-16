import { useCallback } from 'react';
import {
  ChevronDown,
  ChevronUp,
  Pause,
  Play,
  RotateCcw,
  StepForward,
  Terminal,
  Trash2,
} from 'lucide-react';
import { useSimulationStore } from '@/stores/useSimulationStore';
import { useTelemetryStore } from '@/stores/useTelemetryStore';
import { useRobotStore } from '@/stores/useRobotStore';
import { useUiStore } from '@/stores/useUiStore';
import { evaluateMotionClip } from '@/robotics/motion/motionPresets';

export function BottomDock() {
  const collapsed = useUiStore((s) => s.bottomDockCollapsed);
  const bottomDockHeight = useUiStore((s) => s.bottomDockHeight);
  const togglePanel = useUiStore((s) => s.togglePanel);
  const setPanelSize = useUiStore((s) => s.setPanelSize);
  const bottomTab = useUiStore((s) => s.bottomTab);
  const setBottomTab = useUiStore((s) => s.setBottomTab);

  const isPlaying = useSimulationStore((s) => s.isPlaying);
  const emergencyStopped = useSimulationStore((s) => s.emergencyStopped);
  const simTime = useSimulationStore((s) => s.simTime);
  const simSpeed = useSimulationStore((s) => s.physicsConfig.simSpeed);
  const motionClips = useSimulationStore((s) => s.motionClips);
  const activeClipId = useSimulationStore((s) => s.activeClipId);
  const playbackTime = useSimulationStore((s) => s.playbackTime);
  const isClipPlaying = useSimulationStore((s) => s.isClipPlaying);

  const togglePlay = useSimulationStore((s) => s.togglePlay);
  const stepSimulation = useSimulationStore((s) => s.stepSimulation);
  const resetSimulation = useSimulationStore((s) => s.resetSimulation);
  const setPhysicsConfig = useSimulationStore((s) => s.setPhysicsConfig);
  const setActiveClip = useSimulationStore((s) => s.setActiveClip);
  const setClipPlaying = useSimulationStore((s) => s.setClipPlaying);
  const setPlaybackTime = useSimulationStore((s) => s.setPlaybackTime);

  const resetToNeutral = useRobotStore((s) => s.resetToNeutral);
  const setPose = useRobotStore((s) => s.setPose);

  const events = useTelemetryStore((s) => s.events);
  const clearEvents = useTelemetryStore((s) => s.clearEvents);
  const latest = useTelemetryStore((s) => s.latest);

  const activeClip = motionClips.find((c) => c.id === activeClipId) ?? motionClips[0];

  const startResize = useCallback(
    (e: React.MouseEvent<HTMLDivElement>) => {
      if (collapsed) return;
      e.preventDefault();
      const startY = e.clientY;
      const startHeight = bottomDockHeight;
      const onMove = (ev: MouseEvent) => {
        setPanelSize('bottomDockHeight', startHeight + (startY - ev.clientY));
      };
      const onUp = () => {
        window.removeEventListener('mousemove', onMove);
        window.removeEventListener('mouseup', onUp);
      };
      window.addEventListener('mousemove', onMove);
      window.addEventListener('mouseup', onUp);
    },
    [bottomDockHeight, collapsed, setPanelSize],
  );

  return (
    <section
      aria-label="Simulation timeline and console"
      style={{ height: collapsed ? 36 : bottomDockHeight }}
      className="relative hidden md:flex shrink-0 flex-col border-t border-[#292F36] bg-[#111418]"
    >
      {!collapsed && (
        <div
          role="separator"
          aria-orientation="horizontal"
          aria-label="Resize bottom simulation dock"
          onMouseDown={startResize}
          className="absolute -top-1 inset-x-0 z-20 h-2 cursor-ns-resize hover:bg-[#76E34D]/35"
        />
      )}
      {/* Dock Header Bar with Transport Controls */}
      <div className="flex h-9 shrink-0 items-center justify-between border-b border-[#292F36] px-3">
        <div className="flex items-center gap-2">
          <div className="flex items-center gap-1 rounded border border-[#292F36] bg-[#171B20] p-0.5">
            <button
              type="button"
              onClick={togglePlay}
              disabled={emergencyStopped}
              title={isPlaying ? 'Pause simulation' : 'Play simulation'}
              data-testid="sim-play-pause"
              className="rounded p-1 text-[#76E34D] hover:bg-[#20262D] disabled:opacity-40"
            >
              {isPlaying ? <Pause className="h-3.5 w-3.5" /> : <Play className="h-3.5 w-3.5" />}
            </button>
            <button
              type="button"
              onClick={() => stepSimulation()}
              disabled={emergencyStopped}
              title="Step 1/60s"
              data-testid="sim-step"
              className="rounded p-1 text-[#F2F4F5] hover:bg-[#20262D] disabled:opacity-40"
            >
              <StepForward className="h-3.5 w-3.5" />
            </button>
            <button
              type="button"
              onClick={() => {
                resetSimulation();
                resetToNeutral();
                useTelemetryStore.getState().logEvent('info', 'SIM', 'Simulation & pose reset.');
              }}
              title="Reset Simulation"
              data-testid="sim-reset"
              className="rounded p-1 text-[#F2F4F5] hover:bg-[#20262D]"
            >
              <RotateCcw className="h-3.5 w-3.5" />
            </button>
          </div>

          <span className="font-mono text-[11px] text-[#929BA5]">
            t = <strong className="text-[#F2F4F5]">{simTime.toFixed(2)}s</strong>
          </span>

          <div className="flex items-center gap-1 font-mono text-[11px] text-[#929BA5]">
            <span>Speed:</span>
            {[0.25, 0.5, 1, 2].map((spd) => (
              <button
                key={spd}
                type="button"
                onClick={() => setPhysicsConfig({ simSpeed: spd })}
                className={`rounded px-1.5 py-0.5 text-[10px] ${
                  simSpeed === spd
                    ? 'bg-[#76E34D] text-[#090B0D] font-semibold'
                    : 'bg-[#171B20] text-[#929BA5] hover:text-[#F2F4F5]'
                }`}
              >
                {spd}x
              </button>
            ))}
          </div>
        </div>

        <div className="flex items-center gap-2">
          <div className="flex items-center rounded border border-[#292F36] bg-[#171B20] p-0.5 text-[11px]">
            {(['timeline', 'console', 'telemetry'] as const).map((tab) => (
              <button
                key={tab}
                type="button"
                onClick={() => {
                  setBottomTab(tab);
                  if (collapsed) togglePanel('bottomDockCollapsed');
                }}
                className={`rounded px-2 py-0.5 capitalize ${
                  bottomTab === tab
                    ? 'bg-[#292F36] text-[#76E34D] font-medium'
                    : 'text-[#929BA5] hover:text-[#F2F4F5]'
                }`}
              >
                {tab}
              </button>
            ))}
          </div>

          <button
            type="button"
            onClick={() => togglePanel('bottomDockCollapsed')}
            className="rounded p-1 text-[#929BA5] hover:bg-[#171B20] hover:text-[#F2F4F5]"
            aria-label={collapsed ? 'Expand bottom dock' : 'Collapse bottom dock'}
          >
            {collapsed ? <ChevronUp className="h-3.5 w-3.5" /> : <ChevronDown className="h-3.5 w-3.5" />}
          </button>
        </div>
      </div>

      {/* Dock Content */}
      {!collapsed && (
        <div className="flex-1 overflow-hidden p-2.5">
          {bottomTab === 'timeline' && activeClip && (
            <div className="flex h-full flex-col justify-between gap-2">
              <div className="flex flex-wrap items-center justify-between gap-2">
                <div className="flex items-center gap-2">
                  <span className="font-mono text-[10px] uppercase text-[#929BA5]">Clip</span>
                  <select
                    aria-label="Motion Clip Selector"
                    value={activeClip.id}
                    onChange={(e) => setActiveClip(e.target.value)}
                    className="rounded border border-[#292F36] bg-[#171B20] px-2 py-0.5 text-xs text-[#F2F4F5]"
                  >
                    {motionClips.map((c) => (
                      <option key={c.id} value={c.id}>
                        {c.name} ({c.duration.toFixed(1)}s)
                      </option>
                    ))}
                  </select>
                  <button
                    type="button"
                    onClick={() => {
                      if (!isClipPlaying && playbackTime >= activeClip.duration - 0.01) {
                        setPlaybackTime(0);
                      }
                      setClipPlaying(!isClipPlaying);
                    }}
                    className="inline-flex items-center gap-1 rounded border border-[#76E34D]/60 bg-[#76E34D]/15 px-2.5 py-0.5 text-[11px] font-medium text-[#76E34D]"
                  >
                    {isClipPlaying ? 'Pause Clip' : 'Play Clip'}
                  </button>
                </div>
                <span className="font-mono text-[11px] text-[#929BA5]">
                  {playbackTime.toFixed(2)}s / {activeClip.duration.toFixed(2)}s ·{' '}
                  {activeClip.keyframes.length} keyframes
                </span>
              </div>

              {/* Scrubber & Keyframe Markers */}
              <div className="relative rounded border border-[#292F36] bg-[#090B0D] px-3 py-3">
                <input
                  type="range"
                  aria-label="Timeline Scrubber"
                  min={0}
                  max={activeClip.duration}
                  step={0.02}
                  value={playbackTime}
                  onChange={(e) => {
                    const t = Number.parseFloat(e.target.value);
                    setClipPlaying(false);
                    setPlaybackTime(t);
                    setPose(evaluateMotionClip(activeClip, t));
                  }}
                  className="aura-slider w-full"
                />
                <div className="relative mt-2 h-3 w-full">
                  {activeClip.keyframes.map((kf) => (
                    <button
                      key={kf.id}
                      type="button"
                      title={`Keyframe @ ${kf.time.toFixed(2)}s`}
                      onClick={() => {
                        setClipPlaying(false);
                        setPlaybackTime(kf.time);
                        setPose(kf.angles);
                      }}
                      style={{ left: `${(kf.time / Math.max(0.01, activeClip.duration)) * 100}%` }}
                      className="absolute top-0 h-2.5 w-2.5 -translate-x-1/2 rotate-45 border border-[#090B0D] bg-[#76E34D] hover:bg-[#F5B942]"
                    />
                  ))}
                </div>
              </div>
              <div className="text-[10px] text-[#929BA5] truncate">{activeClip.description}</div>
            </div>
          )}

          {bottomTab === 'console' && (
            <div className="flex h-full flex-col">
              <div className="mb-1 flex items-center justify-between text-[10px] text-[#929BA5]">
                <span className="flex items-center gap-1 font-mono">
                  <Terminal className="h-3 w-3 text-[#76E34D]" /> EVENT CONSOLE ({events.length})
                </span>
                <button
                  type="button"
                  onClick={clearEvents}
                  className="inline-flex items-center gap-1 hover:text-[#F2F4F5]"
                >
                  <Trash2 className="h-3 w-3" /> Clear
                </button>
              </div>
              <div className="flex-1 overflow-y-auto rounded border border-[#292F36] bg-[#090B0D] p-2 font-mono text-[11px] space-y-1">
                {events.map((ev) => (
                  <div key={ev.id} className="flex items-start gap-2">
                    <span className="text-[#929BA5] shrink-0">[{ev.timestamp}]</span>
                    <span
                      className={`shrink-0 ${
                        ev.level === 'error'
                          ? 'text-[#EF5350]'
                          : ev.level === 'warn'
                            ? 'text-[#F5B942]'
                            : ev.level === 'success'
                              ? 'text-[#76E34D]'
                              : 'text-[#929BA5]'
                      }`}
                    >
                      [{ev.source}]
                    </span>
                    <span className="text-[#F2F4F5]">{ev.message}</span>
                  </div>
                ))}
              </div>
            </div>
          )}

          {bottomTab === 'telemetry' && (
            <div className="grid h-full grid-cols-2 md:grid-cols-4 gap-2 font-mono text-[11px]">
              <div className="rounded border border-[#292F36] bg-[#171B20] p-2">
                <div className="text-[10px] text-[#929BA5]">RENDER / PHYSICS</div>
                <div className="mt-1 text-sm text-[#76E34D]">
                  {latest ? `${latest.fps.toFixed(1)} FPS` : 'N/A'}
                </div>
                <div className="text-[10px] text-[#929BA5]">
                  Physics: {latest ? `${latest.physicsHz.toFixed(0)} Hz` : '-- Hz'}
                </div>
              </div>
              <div className="rounded border border-[#292F36] bg-[#171B20] p-2">
                <div className="text-[10px] text-[#929BA5]">CENTER OF MASS (WORLD)</div>
                <div className="mt-1 text-xs text-[#F2F4F5]">
                  {latest
                    ? `${latest.comX.toFixed(3)}, ${latest.comY.toFixed(3)}, ${latest.comZ.toFixed(3)} m`
                    : 'N/A'}
                </div>
                <div className="text-[10px] text-[#929BA5]">
                  {latest?.staticallyStable ? 'Inside support hull' : 'Outside support hull'}
                </div>
              </div>
              <div className="rounded border border-[#292F36] bg-[#171B20] p-2">
                <div className="text-[10px] text-[#929BA5]">RIGHT END-EFFECTOR</div>
                <div className="mt-1 text-xs text-[#F2F4F5]">
                  {latest
                    ? `${latest.rightHandX.toFixed(3)}, ${latest.rightHandY.toFixed(3)}, ${latest.rightHandZ.toFixed(3)} m`
                    : 'N/A'}
                </div>
                <div className="text-[10px] text-[#929BA5]">
                  IK Err:{' '}
                  {latest?.ikTargetErrorMeters !== null && latest?.ikTargetErrorMeters !== undefined
                    ? `${(latest.ikTargetErrorMeters * 100).toFixed(2)} cm`
                    : 'N/A'}
                </div>
              </div>
              <div className="rounded border border-[#292F36] bg-[#171B20] p-2">
                <div className="text-[10px] text-[#929BA5]">TORSO & CONTACT</div>
                <div className="mt-1 text-xs text-[#F2F4F5]">
                  {latest
                    ? `P ${latest.bodyPitchDeg.toFixed(1)}° / R ${latest.bodyRollDeg.toFixed(1)}°`
                    : 'N/A'}
                </div>
                <div className="text-[10px] text-[#929BA5]">
                  L:{latest?.leftFootContact ? 'ON' : 'OFF'} · R:{latest?.rightFootContact ? 'ON' : 'OFF'}
                </div>
              </div>
            </div>
          )}
        </div>
      )}
    </section>
  );
}
