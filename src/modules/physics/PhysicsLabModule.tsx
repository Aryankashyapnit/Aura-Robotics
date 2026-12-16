import { useEffect, useState } from 'react';
import { OctagonAlert, Pause, Play, Plus, RotateCcw, Trash2 } from 'lucide-react';
import { useSimulationStore } from '@/stores/useSimulationStore';
import { useRobotStore } from '@/stores/useRobotStore';
import { useUiStore } from '@/stores/useUiStore';
import { useTelemetryStore } from '@/stores/useTelemetryStore';
import { liveFrameState } from '@/robotics/model/liveFrameState';
import { ActionButton, CompactSlider, SectionHeader, StatRow } from '@/components/ui/EngineeringControls';
import type { PlaygroundObjectType } from '@/types/robotics';

const SPAWN_TYPES: { type: PlaygroundObjectType; label: string }[] = [
  { type: 'cube', label: '+ Cube' },
  { type: 'sphere', label: '+ Sphere' },
  { type: 'ramp', label: '+ Ramp' },
  { type: 'platform', label: '+ Platform' },
  { type: 'obstacle', label: '+ Obstacle' },
  { type: 'table', label: '+ Table' },
  { type: 'chair', label: '+ Bench' },
  { type: 'container', label: '+ Bin' },
];

export function PhysicsLabModule() {
  const simulationMode = useSimulationStore((s) => s.simulationMode);
  const isPlaying = useSimulationStore((s) => s.isPlaying);
  const emergencyStopped = useSimulationStore((s) => s.emergencyStopped);
  const physicsConfig = useSimulationStore((s) => s.physicsConfig);
  const playgroundObjects = useSimulationStore((s) => s.playgroundObjects);

  const setSimulationMode = useSimulationStore((s) => s.setSimulationMode);
  const setPlaying = useSimulationStore((s) => s.setPlaying);
  const togglePlay = useSimulationStore((s) => s.togglePlay);
  const setPhysicsConfig = useSimulationStore((s) => s.setPhysicsConfig);
  const spawnPlaygroundObject = useSimulationStore((s) => s.spawnPlaygroundObject);
  const updatePlaygroundObjectMass = useSimulationStore((s) => s.updatePlaygroundObjectMass);
  const removePlaygroundObject = useSimulationStore((s) => s.removePlaygroundObject);
  const resetPlaygroundObjects = useSimulationStore((s) => s.resetPlaygroundObjects);
  const resetSimulation = useSimulationStore((s) => s.resetSimulation);
  const emergencyStop = useSimulationStore((s) => s.emergencyStop);
  const clearEmergencyStop = useSimulationStore((s) => s.clearEmergencyStop);
  const resetToNeutral = useRobotStore((s) => s.resetToNeutral);

  const showStability = useUiStore((s) => s.showStability);
  const toggleFlag = useUiStore((s) => s.toggleFlag);

  const [, setTick] = useState(0);
  useEffect(() => {
    const id = setInterval(() => setTick((t) => (t + 1) % 1000), 150);
    return () => clearInterval(id);
  }, []);

  const st = liveFrameState.stability;

  return (
    <div className="space-y-3">
      {/* Mode Selector */}
      <div className="rounded border border-[#292F36] bg-[#171B20] p-2.5 space-y-2">
        <SectionHeader title="Simulation Solver Mode" />
        <div className="grid grid-cols-2 gap-1.5">
          <button
            type="button"
            data-testid="mode-kinematic"
            onClick={() => {
              setSimulationMode('kinematic');
              if (!emergencyStopped) setPlaying(true);
              useTelemetryStore.getState().logEvent('info', 'PHYSICS', 'Switched to Kinematic Mode.');
            }}
            className={`rounded border px-2 py-1.5 text-[11px] font-medium ${
              simulationMode === 'kinematic'
                ? 'border-[#76E34D] bg-[#76E34D]/15 text-[#76E34D]'
                : 'border-[#292F36] bg-[#111418] text-[#929BA5]'
            }`}
          >
            Kinematic Mode
          </button>
          <button
            type="button"
            data-testid="mode-dynamic"
            onClick={() => {
              setSimulationMode('dynamic');
              if (!emergencyStopped) setPlaying(true);
              useTelemetryStore
                .getState()
                .logEvent('warn', 'PHYSICS', 'Switched to Rapier Dynamic Mode (articulated gravity active).');
            }}
            className={`rounded border px-2 py-1.5 text-[11px] font-medium ${
              simulationMode === 'dynamic'
                ? 'border-[#F5B942] bg-[#F5B942]/15 text-[#F5B942]'
                : 'border-[#292F36] bg-[#111418] text-[#929BA5]'
            }`}
          >
            Dynamic Physics
          </button>
        </div>

        <div className="flex gap-1.5">
          <ActionButton
            variant={isPlaying ? 'secondary' : 'primary'}
            disabled={emergencyStopped}
            onClick={togglePlay}
            data-testid="physics-play-pause"
          >
            {isPlaying ? <Pause className="h-3.5 w-3.5" /> : <Play className="h-3.5 w-3.5" />}
            {isPlaying ? 'Pause' : 'Run'}
          </ActionButton>
          {emergencyStopped ? (
            <ActionButton variant="primary" className="flex-1" onClick={clearEmergencyStop}>
              Release E-Stop
            </ActionButton>
          ) : (
            <ActionButton variant="danger" className="flex-1" onClick={emergencyStop}>
              <OctagonAlert className="h-3.5 w-3.5" /> E-Stop
            </ActionButton>
          )}
          <ActionButton
            className="flex-1"
            onClick={() => {
              resetSimulation();
              resetToNeutral();
            }}
            data-testid="physics-reset-btn"
          >
            <RotateCcw className="h-3.5 w-3.5" /> Reset Sim
          </ActionButton>
        </div>

        <p className="text-[10px] text-[#929BA5]">
          {simulationMode === 'dynamic'
            ? 'Rapier 3D fixed 1/60s rigid bodies & 14 primary hinge motors active (21 auxiliary DOFs require MuJoCo backend). Autonomous walking is NOT enabled.'
            : 'Kinematic mode drives fixed 1/60s hand colliders & grounded leg poses while physics objects remain interactive.'}
        </p>
      </div>

      {/* Physics World Parameters */}
      <div className="rounded border border-[#292F36] bg-[#171B20] p-2.5 space-y-2">
        <SectionHeader title="Rapier Parameters" />
        <CompactSlider
          label="Gravity Y"
          value={physicsConfig.gravity}
          min={-20}
          max={0}
          step={0.1}
          unit="m/s²"
          onChange={(v) => setPhysicsConfig({ gravity: v })}
        />
        <CompactSlider
          label="Surface Friction"
          value={physicsConfig.friction}
          min={0.05}
          max={2.0}
          step={0.05}
          onChange={(v) => setPhysicsConfig({ friction: v })}
        />
        <CompactSlider
          label="Restitution"
          value={physicsConfig.restitution}
          min={0}
          max={0.95}
          step={0.05}
          onChange={(v) => setPhysicsConfig({ restitution: v })}
        />
        <CompactSlider
          label="Motor Gain Scale"
          value={physicsConfig.motorStrength}
          min={0.1}
          max={3.0}
          step={0.1}
          unit="x"
          onChange={(v) => setPhysicsConfig({ motorStrength: v })}
        />
        <CompactSlider
          label="Damping Scale"
          value={physicsConfig.jointDamping}
          min={0.1}
          max={3.0}
          step={0.1}
          unit="x"
          onChange={(v) => setPhysicsConfig({ jointDamping: v })}
        />
      </div>

      {/* Balance & Static Stability */}
      <div className="rounded border border-[#292F36] bg-[#171B20] p-2.5 space-y-1.5">
        <SectionHeader
          title="Balance & Static Stability"
          right={
            <label className="flex items-center gap-1 text-[10px] text-[#76E34D] cursor-pointer">
              <input
                type="checkbox"
                checked={showStability}
                onChange={() => toggleFlag('showStability')}
                className="accent-[#76E34D]"
              />
              Overlay
            </label>
          }
        />
        <StatRow
          label="Est. Center of Mass"
          value={`${st.comWorld.map((v) => v.toFixed(3)).join(', ')} m`}
        />
        <StatRow
          label="Static Indicator"
          value={st.isStaticallyStable ? 'COM INSIDE POLYGON' : 'COM OUTSIDE POLYGON'}
          accent={st.isStaticallyStable ? 'green' : 'red'}
        />
        <StatRow label="Margin to Edge" value={`${(st.marginToEdgeMeters * 100).toFixed(2)} cm`} />
        <StatRow
          label="Foot Contacts"
          value={`L: ${st.leftFootContact ? 'CONTACT' : 'AIR'} | R: ${st.rightFootContact ? 'CONTACT' : 'AIR'}`}
        />
        {simulationMode === 'dynamic' && (
          <>
            <StatRow
              label="Mech. Energy (KE / PE)"
              value={`${liveFrameState.kineticEnergyJ.toFixed(1)} J / ${liveFrameState.potentialEnergyJ.toFixed(0)} J`}
            />
            <StatRow
              label="Fall Monitor"
              value={liveFrameState.dynamicFallDetected ? 'FALL DETECTED' : 'UPRIGHT / NOMINAL'}
              accent={liveFrameState.dynamicFallDetected ? 'red' : 'green'}
            />
          </>
        )}
        <p className="mt-1 rounded bg-[#090B0D] p-1.5 text-[10px] text-[#929BA5]">
          Static COM projection inside the support polygon is a simplified static stability indicator,
          not equivalent to full dynamic bipedal balance.
        </p>
      </div>

      {/* Playground Spawner */}
      <div className="rounded border border-[#292F36] bg-[#171B20] p-2.5 space-y-2">
        <SectionHeader
          title={`Playground Objects (${playgroundObjects.length})`}
          right={
            <button
              type="button"
              onClick={resetPlaygroundObjects}
              className="text-[10px] text-[#929BA5] hover:text-[#F2F4F5]"
            >
              Reset Props
            </button>
          }
        />
        <div className="grid grid-cols-3 gap-1">
          {SPAWN_TYPES.map((sp) => (
            <ActionButton
              key={sp.type}
              data-testid={`spawn-${sp.type}`}
              onClick={() => {
                spawnPlaygroundObject(sp.type);
                useTelemetryStore.getState().logEvent('info', 'PLAYGROUND', `Spawned ${sp.type}.`);
              }}
            >
              <Plus className="h-3 w-3" /> {sp.type}
            </ActionButton>
          ))}
        </div>

        <div className="max-h-36 overflow-y-auto space-y-1">
          {playgroundObjects.map((obj) => (
            <div
              key={obj.id}
              className="flex items-center justify-between rounded border border-[#292F36]/70 bg-[#111418] px-2 py-1 text-[11px]"
            >
              <div className="flex items-center gap-2 min-w-0">
                <span
                  className="h-2.5 w-2.5 shrink-0 rounded-sm"
                  style={{ backgroundColor: obj.color }}
                />
                <span className="truncate text-[#F2F4F5]">{obj.name}</span>
              </div>
              <div className="flex items-center gap-1.5 shrink-0">
                {!obj.isStatic ? (
                  <label className="flex items-center gap-1 font-mono text-[10px] text-[#929BA5]">
                    <input
                      type="number"
                      aria-label={`${obj.name} mass kg`}
                      value={obj.massKg}
                      min={0.1}
                      max={100}
                      step={0.1}
                      onChange={(e) => {
                        const val = Number.parseFloat(e.target.value);
                        if (!Number.isNaN(val)) updatePlaygroundObjectMass(obj.id, val);
                      }}
                      className="no-spinners w-12 rounded border border-[#292F36] bg-[#090B0D] px-1 py-0.5 text-right font-mono text-[10px] text-[#F2F4F5]"
                    />
                    <span>kg</span>
                  </label>
                ) : (
                  <span className="font-mono text-[10px] text-[#929BA5]">STATIC</span>
                )}
                <button
                  type="button"
                  onClick={() => removePlaygroundObject(obj.id)}
                  className="text-[#929BA5] hover:text-[#EF5350]"
                  aria-label={`Remove ${obj.name}`}
                >
                  <Trash2 className="h-3 w-3" />
                </button>
              </div>
            </div>
          ))}
        </div>
      </div>
    </div>
  );
}
