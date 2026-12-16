import { useState } from 'react';
import {
  CircleDot,
  Crosshair,
  Download,
  Pause,
  Play,
  Plus,
  Trash2,
  Upload,
} from 'lucide-react';
import { useRobotStore } from '@/stores/useRobotStore';
import { useSimulationStore } from '@/stores/useSimulationStore';
import { useTelemetryStore } from '@/stores/useTelemetryStore';
import { evaluateMotionClip } from '@/robotics/motion/motionPresets';
import {
  computeStandingBalanceTrimPose,
  solveArmInverseKinematics,
  solveLegSquatIk,
} from '@/robotics/kinematics/kinematics';
import { useSteppingStore } from '@/robotics/kinematics/steppingController';
import { NAV_WAYPOINTS, buildObstacleMap, planAStarPath } from '@/robotics/navigation/aStarPlanner';
import { useUiStore } from '@/stores/useUiStore';
import { useManipulationStore } from '@/robotics/manipulation/manipulationController';
import { getLivePlaygroundObjects, liveFrameState } from '@/robotics/model/liveFrameState';
import { triggerTextDownload } from '@/services/telemetryExport';
import { ActionButton, CompactSlider, SectionHeader, StatRow } from '@/components/ui/EngineeringControls';
import type { MotionClip } from '@/types/robotics';

export function MotionLabModule() {
  const targetAngles = useRobotStore((s) => s.targetAngles);
  const ik = useRobotStore((s) => s.ik);
  const setIkConfig = useRobotStore((s) => s.setIkConfig);
  const setPose = useRobotStore((s) => s.setPose);

  const simulationMode = useSimulationStore((s) => s.simulationMode);
  const setSimulationMode = useSimulationStore((s) => s.setSimulationMode);
  const motionClips = useSimulationStore((s) => s.motionClips);
  const activeClipId = useSimulationStore((s) => s.activeClipId);
  const playbackTime = useSimulationStore((s) => s.playbackTime);
  const playbackLoop = useSimulationStore((s) => s.playbackLoop);
  const isClipPlaying = useSimulationStore((s) => s.isClipPlaying);
  const isRecordingClip = useSimulationStore((s) => s.isRecordingClip);
  const recordedKeyframes = useSimulationStore((s) => s.recordedKeyframes);

  const setActiveClip = useSimulationStore((s) => s.setActiveClip);
  const setClipPlaying = useSimulationStore((s) => s.setClipPlaying);
  const setPlaybackTime = useSimulationStore((s) => s.setPlaybackTime);
  const setPlaybackLoop = useSimulationStore((s) => s.setPlaybackLoop);
  const addKeyframeToActiveClip = useSimulationStore((s) => s.addKeyframeToActiveClip);
  const deleteKeyframeFromActiveClip = useSimulationStore((s) => s.deleteKeyframeFromActiveClip);
  const toggleKeyframeEasing = useSimulationStore((s) => s.toggleKeyframeEasing);
  const importMotionClip = useSimulationStore((s) => s.importMotionClip);
  const startRecordingClip = useSimulationStore((s) => s.startRecordingClip);
  const stopRecordingClip = useSimulationStore((s) => s.stopRecordingClip);

  const recNameState = useState('Recorded Reach');
  const recName = recNameState[0];
  const setRecName = recNameState[1];
  const [squatDepthCm, setSquatDepthCm] = useState(0);
  const stepping = useSteppingStore();
  const manip = useManipulationStore();
  const playgroundObjects = useSimulationStore((s) => s.playgroundObjects);
  const [pickObjId, setPickObjId] = useState('obj_red_cube');
  const [destBinId, setDestBinId] = useState('obj_target_bin');
  const activeClip = motionClips.find((c) => c.id === activeClipId) ?? motionClips[0]!;

  const runIkSolve = (targetOverride?: [number, number, number]) => {
    if (simulationMode !== 'kinematic') {
      setSimulationMode('kinematic');
    }
    const tgt = targetOverride ?? ik.target;
    const res = solveArmInverseKinematics({
      arm: ik.arm,
      target: tgt,
      initialPose: useRobotStore.getState().targetAngles,
      rootPosition: liveFrameState.rootPosition,
      includeWaist: ik.includeWaist,
      damping: ik.damping,
      maxIterations: 75,
    });
    setPose(res.pose);
    setIkConfig({
      target: tgt,
      lastErrorMeters: res.errorMeters,
      converged: res.converged,
    });
    useTelemetryStore
      .getState()
      .logEvent(
        res.converged ? 'success' : 'warn',
        'IK',
        `${ik.arm.toUpperCase()} arm IK solved in ${res.iterationsUsed} iters (err ${(res.errorMeters * 100).toFixed(2)} cm).`,
      );
  };

  const handleExportMotion = () => {
    triggerTextDownload(
      `${activeClip.id}.motion.json`,
      JSON.stringify(activeClip, null, 2),
      'application/json',
    );
    useTelemetryStore.getState().logEvent('info', 'MOTION', `Exported "${activeClip.name}" JSON.`);
  };

  const handleImportMotion = (file: File | undefined) => {
    if (!file) return;
    const reader = new FileReader();
    reader.onload = () => {
      try {
        const parsed = JSON.parse(String(reader.result)) as MotionClip;
        if (!parsed.id || !parsed.name || !Array.isArray(parsed.keyframes)) {
          throw new Error('Missing id, name, or keyframes array.');
        }
        importMotionClip(parsed);
        useTelemetryStore.getState().logEvent('success', 'MOTION', `Imported motion "${parsed.name}".`);
      } catch (err) {
        useTelemetryStore
          .getState()
          .logEvent('error', 'MOTION', `Import failed: ${err instanceof Error ? err.message : 'Invalid JSON'}`);
      }
    };
    reader.readAsText(file);
  };

  const activeEe =
    ik.arm === 'left' ? liveFrameState.endEffectors.leftHand : liveFrameState.endEffectors.rightHand;

  return (
    <div className="space-y-3">
      {/* Control Mode Distinction Banner */}
      <div className="rounded border border-[#292F36] bg-[#171B20] p-2 text-[10px] leading-relaxed text-[#929BA5]">
        <strong className="text-[#F2F4F5]">Kinematic Motion Mode:</strong> Presets and IK compute
        joint-space trajectories and kinematic arm reaching. <em>Walking Preview</em> is a
        keyframed gait animation, not autonomous dynamic locomotion.
      </div>

      {/* Inverse Kinematics Solver */}
      <div className="rounded border border-[#292F36] bg-[#171B20] p-2.5 space-y-2.5">
        <SectionHeader
          title="Arm Inverse Kinematics (DLS)"
          right={
            <label className="flex items-center gap-1 text-[10px] text-[#76E34D] cursor-pointer">
              <input
                type="checkbox"
                checked={ik.enabled}
                onChange={(e) => setIkConfig({ enabled: e.target.checked })}
                data-testid="ik-enable-toggle"
                className="accent-[#76E34D]"
              />
              3D Gizmo
            </label>
          }
        />

        <div className="grid grid-cols-2 gap-1.5">
          {(['left', 'right'] as const).map((arm) => (
            <button
              key={arm}
              type="button"
              onClick={() => {
                const nextTgt: [number, number, number] =
                  arm === 'left' ? [0.24, 1.05, 0.42] : [-0.24, 1.05, 0.42];
                const armEe =
                  arm === 'left'
                    ? liveFrameState.endEffectors.leftHand
                    : liveFrameState.endEffectors.rightHand;
                const err = Math.hypot(
                  nextTgt[0] - armEe[0],
                  nextTgt[1] - armEe[1],
                  nextTgt[2] - armEe[2],
                );
                setIkConfig({
                  arm,
                  target: nextTgt,
                  lastErrorMeters: err,
                  converged: err <= 0.015,
                });
              }}
              className={`rounded border px-2 py-1 text-[11px] capitalize ${
                ik.arm === arm
                  ? 'border-[#76E34D] bg-[#76E34D]/15 text-[#76E34D] font-medium'
                  : 'border-[#292F36] bg-[#111418] text-[#929BA5]'
              }`}
            >
              {arm} Arm
            </button>
          ))}
        </div>

        <div className="space-y-1.5">
          <CompactSlider
            label="Target X"
            value={ik.target[0]}
            min={-0.75}
            max={0.75}
            step={0.01}
            unit="m"
            onChange={(x) => runIkSolve([x, ik.target[1], ik.target[2]])}
          />
          <CompactSlider
            label="Target Y"
            value={ik.target[1]}
            min={0.35}
            max={1.85}
            step={0.01}
            unit="m"
            onChange={(y) => runIkSolve([ik.target[0], y, ik.target[2]])}
          />
          <CompactSlider
            label="Target Z"
            value={ik.target[2]}
            min={-0.35}
            max={0.75}
            step={0.01}
            unit="m"
            onChange={(z) => runIkSolve([ik.target[0], ik.target[1], z])}
          />
        </div>

        <label className="flex items-center gap-2 text-[11px] text-[#929BA5] cursor-pointer">
          <input
            type="checkbox"
            checked={ik.includeWaist}
            onChange={(e) => setIkConfig({ includeWaist: e.target.checked })}
            className="accent-[#76E34D]"
          />
          Include Waist Yaw/Pitch in IK Chain
        </label>

        <ActionButton
          variant="primary"
          className="w-full"
          onClick={() => runIkSolve()}
          data-testid="ik-solve-btn"
        >
          <Crosshair className="h-3.5 w-3.5" /> Solve IK to Target
        </ActionButton>

        <div className="border-t border-[#292F36] pt-1.5">
          <StatRow label="End-Effector" value={activeEe.map((v) => v.toFixed(3)).join(', ')} />
          <StatRow
            label="Target Error"
            value={`${(ik.lastErrorMeters * 100).toFixed(2)} cm`}
            accent={ik.converged ? 'green' : 'amber'}
          />
        </div>
      </div>

      {/* Grounded Foot-Target Leg IK Squat */}
      <div className="rounded border border-[#292F36] bg-[#171B20] p-2.5 space-y-2">
        <SectionHeader title="Grounded Leg Squat IK" />
        <CompactSlider
          label="Pelvis Drop (Feet Planted)"
          value={squatDepthCm}
          min={0}
          max={36}
          step={1}
          unit="cm"
          onChange={(cm) => {
            setSquatDepthCm(cm);
            if (simulationMode !== 'kinematic') setSimulationMode('kinematic');
            const next = solveLegSquatIk(cm / 100, useRobotStore.getState().targetAngles);
            setPose(next);
          }}
        />
        <div className="text-[10px] text-[#929BA5]">
          Solves bilateral hip/knee/ankle flexion while anchoring soles at <span className="font-mono text-[#76E34D]">Y = 0.000 m</span>.
        </div>
      </div>

      {/* Controlled Stepping, Turning & A* Navigation */}
      <div className="rounded border border-[#292F36] bg-[#171B20] p-2.5 space-y-2">
        <SectionHeader title="Autonomous Locomotion & A* Nav" />
        <div className="grid grid-cols-4 gap-1">
          <ActionButton
            onClick={() => stepping.stepRelative(0.45)}
            data-testid="step-forward-btn"
          >
            Fwd +0.45m
          </ActionButton>
          <ActionButton
            onClick={() => stepping.stepRelative(-0.45)}
            data-testid="step-backward-btn"
          >
            Back -0.45m
          </ActionButton>
          <ActionButton
            onClick={() => stepping.turnBy(Math.PI / 2, 'Turning left 90°')}
            data-testid="turn-left-btn"
          >
            Turn L 90°
          </ActionButton>
          <ActionButton
            onClick={() => stepping.turnBy(-Math.PI / 2, 'Turning right 90°')}
            data-testid="turn-right-btn"
          >
            Turn R 90°
          </ActionButton>
        </div>
        <div className="grid grid-cols-3 gap-1">
          {Object.values(NAV_WAYPOINTS).map((wp) => (
            <ActionButton
              key={wp.id}
              data-testid={`nav-wp-${wp.id}`}
              onClick={() => {
                const env = useUiStore.getState().environment;
                const obstacles = buildObstacleMap(env, playgroundObjects);
                const plan = planAStarPath(
                  { x: stepping.currentX, z: stepping.currentZ },
                  { x: wp.x, z: wp.z },
                  obstacles,
                );
                if (plan.success) {
                  stepping.startPath(
                    plan.waypoints,
                    `A* → ${wp.label} (${plan.totalDistanceM.toFixed(2)} m)`,
                  );
                } else {
                  useTelemetryStore
                    .getState()
                    .logEvent('warn', 'NAVIGATION', plan.blockedReason ?? 'A* path blocked');
                }
              }}
            >
              {wp.id === 'workstation_1'
                ? 'WS-1'
                : wp.id === 'workstation_2'
                  ? 'WS-2'
                  : wp.id === 'charging_station'
                    ? 'Charger'
                    : wp.id === 'storage_rack'
                      ? 'Rack'
                      : 'Home'}
            </ActionButton>
          ))}
          <ActionButton
            onClick={() => {
              if (simulationMode !== 'kinematic') setSimulationMode('kinematic');
              const balanced = computeStandingBalanceTrimPose(useRobotStore.getState().targetAngles);
              setPose(balanced);
              useTelemetryStore.getState().logEvent('info', 'BALANCE', 'Applied closed-loop standing balance trim.');
            }}
            data-testid="balance-trim-btn"
          >
            Balance
          </ActionButton>
        </div>
        <StatRow
          label="Locomotion"
          value={`${stepping.phase.toUpperCase()} (${stepping.stepsCompleted} steps)`}
          accent={stepping.phase === 'stepping' || stepping.phase === 'turning' ? 'amber' : 'default'}
        />
        <div className="text-[10px] text-[#929BA5]">{stepping.currentAction}</div>
      </div>

      {/* Physical Object Manipulation (IK + Finger Grasp + Bin Verification) */}
      <div className="rounded border border-[#292F36] bg-[#171B20] p-2.5 space-y-2">
        <SectionHeader title="Object Pick & Place (IK + Grasp)" />
        <div className="grid grid-cols-2 gap-1.5 text-[11px]">
          <select
            aria-label="Object to grasp"
            value={pickObjId}
            onChange={(e) => setPickObjId(e.target.value)}
            className="rounded border border-[#292F36] bg-[#090B0D] px-1.5 py-1 text-[#F2F4F5]"
          >
            {getLivePlaygroundObjects(playgroundObjects)
              .filter((o) => !o.isStatic && (o.type === 'cube' || o.type === 'sphere'))
              .map((o) => (
                <option key={o.id} value={o.id}>
                  {o.name}
                </option>
              ))}
          </select>
          <select
            aria-label="Destination container"
            value={destBinId}
            onChange={(e) => setDestBinId(e.target.value)}
            className="rounded border border-[#292F36] bg-[#090B0D] px-1.5 py-1 text-[#F2F4F5]"
          >
            {playgroundObjects
              .filter((o) => o.type === 'container')
              .map((o) => (
                <option key={o.id} value={o.id}>
                  {o.name}
                </option>
              ))}
          </select>
        </div>

        <div className="flex gap-1.5">
          <ActionButton
            variant="primary"
            className="flex-1"
            data-testid="manipulation-start-btn"
            onClick={() => manip.startPickAndPlace(pickObjId, destBinId)}
          >
            <Play className="h-3.5 w-3.5" /> Pick &amp; Place
          </ActionButton>
          {manip.phase !== 'idle' && manip.phase !== 'succeeded' && manip.phase !== 'failed' && manip.phase !== 'stopped' && (
            <ActionButton variant="danger" onClick={() => manip.cancelManipulation(false)}>
              Abort
            </ActionButton>
          )}
        </div>

        <div className="space-y-1">
          <div className="h-1.5 w-full overflow-hidden rounded bg-[#090B0D]">
            <div
              className={`h-full transition-[width] duration-150 ${
                manip.phase === 'failed' || manip.phase === 'stopped'
                  ? 'bg-[#EF5350]'
                  : 'bg-[#76E34D]'
              }`}
              style={{ width: `${manip.progressPct}%` }}
            />
          </div>
          <StatRow label="Stage" value={manip.phase.toUpperCase()} accent={manip.verifiedInsideContainer ? 'green' : 'default'} />
          <div className="text-[10px] text-[#929BA5]">{manip.currentAction}</div>
          {manip.failureReason && (
            <div className="rounded border border-[#EF5350]/50 bg-[#EF5350]/10 p-1 text-[10px] text-[#EF5350]">
              {manip.failureReason}
            </div>
          )}
        </div>
      </div>

      {/* Motion Presets & Keyframe Editor */}
      <div className="rounded border border-[#292F36] bg-[#171B20] p-2.5 space-y-2.5">
        <SectionHeader title="Motion Presets & Keyframes" />

        <div className="grid grid-cols-2 gap-1">
          {motionClips.map((clip) => (
            <button
              key={clip.id}
              type="button"
              onClick={() => {
                setActiveClip(clip.id);
                setClipPlaying(true);
              }}
              className={`truncate rounded border px-2 py-1 text-left text-[11px] ${
                activeClip.id === clip.id
                  ? 'border-[#76E34D] bg-[#76E34D]/15 text-[#76E34D] font-medium'
                  : 'border-[#292F36] bg-[#111418] text-[#F2F4F5] hover:border-[#76E34D]/50'
              }`}
              title={clip.description}
            >
              {clip.name}
            </button>
          ))}
        </div>

        <div className="flex items-center gap-1.5">
          <ActionButton
            variant="primary"
            className="flex-1"
            onClick={() => {
              if (simulationMode !== 'kinematic') setSimulationMode('kinematic');
              if (!isClipPlaying && playbackTime >= activeClip.duration - 0.01) setPlaybackTime(0);
              setClipPlaying(!isClipPlaying);
            }}
            data-testid="motion-play-btn"
          >
            {isClipPlaying ? <Pause className="h-3.5 w-3.5" /> : <Play className="h-3.5 w-3.5" />}
            {isClipPlaying ? 'Pause' : 'Play Clip'}
          </ActionButton>
          <label className="flex items-center gap-1 rounded border border-[#292F36] bg-[#111418] px-2 py-1 text-[11px] cursor-pointer">
            <input
              type="checkbox"
              checked={playbackLoop}
              onChange={(e) => setPlaybackLoop(e.target.checked)}
              className="accent-[#76E34D]"
            />
            Loop
          </label>
        </div>

        <CompactSlider
          label="Scrub Time"
          value={playbackTime}
          min={0}
          max={activeClip.duration}
          step={0.02}
          unit="s"
          onChange={(t) => {
            setClipPlaying(false);
            setPlaybackTime(t);
            setPose(evaluateMotionClip(activeClip, t));
          }}
        />

        <div className="flex items-center gap-1.5">
          <ActionButton
            className="flex-1"
            onClick={() => {
              addKeyframeToActiveClip({
                id: `kf_${Date.now()}`,
                time: Number(playbackTime.toFixed(2)),
                angles: { ...targetAngles },
                easing: 'smooth',
              });
              useTelemetryStore.getState().logEvent('info', 'MOTION', `Added keyframe @ ${playbackTime.toFixed(2)}s.`);
            }}
          >
            <Plus className="h-3 w-3" /> Add Keyframe
          </ActionButton>
          <ActionButton onClick={handleExportMotion} title="Export Motion JSON">
            <Download className="h-3 w-3" /> JSON
          </ActionButton>
          <label className="inline-flex cursor-pointer items-center gap-1 rounded border border-[#292F36] bg-[#171B20] px-2 py-1 text-[11px] hover:bg-[#20262D]">
            <Upload className="h-3 w-3" />
            <span>Import</span>
            <input
              type="file"
              accept="application/json"
              className="hidden"
              onChange={(e) => handleImportMotion(e.target.files?.[0])}
            />
          </label>
        </div>

        {/* Keyframe List */}
        <div className="max-h-32 overflow-y-auto space-y-1">
          {activeClip.keyframes.map((kf) => (
            <div
              key={kf.id}
              className="flex items-center justify-between rounded border border-[#292F36]/70 bg-[#111418] px-2 py-1 text-[11px]"
            >
              <button
                type="button"
                onClick={() => {
                  setClipPlaying(false);
                  setPlaybackTime(kf.time);
                  setPose(kf.angles);
                }}
                className="font-mono text-[#F2F4F5] hover:text-[#76E34D]"
              >
                t = {kf.time.toFixed(2)}s
              </button>
              <div className="flex items-center gap-1.5">
                <button
                  type="button"
                  onClick={() => toggleKeyframeEasing(kf.id)}
                  className="rounded border border-[#292F36] bg-[#090B0D] px-1.5 py-0.5 font-mono text-[9px] text-[#929BA5] hover:text-[#76E34D]"
                  title="Toggle linear / smooth easing"
                >
                  {kf.easing}
                </button>
                <button
                  type="button"
                  onClick={() => deleteKeyframeFromActiveClip(kf.id)}
                  disabled={activeClip.keyframes.length <= 1}
                  className="text-[#929BA5] hover:text-[#EF5350] disabled:opacity-30"
                  title="Delete keyframe"
                >
                  <Trash2 className="h-3 w-3" />
                </button>
              </div>
            </div>
          ))}
        </div>

        {/* Record Motion */}
        <div className="border-t border-[#292F36] pt-2 flex items-center gap-1.5">
          <input
            type="text"
            value={recName}
            onChange={(e) => setRecName(e.target.value)}
            className="flex-1 min-w-0 rounded border border-[#292F36] bg-[#090B0D] px-2 py-1 text-[11px] text-[#F2F4F5]"
            placeholder="Clip name..."
          />
          {isRecordingClip ? (
            <ActionButton variant="danger" onClick={() => stopRecordingClip(recName)}>
              Stop Rec ({recordedKeyframes.length})
            </ActionButton>
          ) : (
            <ActionButton onClick={startRecordingClip}>
              <CircleDot className="h-3 w-3 text-[#EF5350]" /> Record
            </ActionButton>
          )}
        </div>
      </div>
    </div>
  );
}
