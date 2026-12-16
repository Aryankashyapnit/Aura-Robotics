import { useState } from 'react';
import { Download, Play, Trash2 } from 'lucide-react';
import {
  Bar,
  BarChart,
  CartesianGrid,
  Line,
  LineChart,
  ResponsiveContainer,
  Tooltip,
  XAxis,
  YAxis,
} from 'recharts';
import { createNeutralPose } from '@/robotics/joints/jointConfig';
import { solveArmInverseKinematics } from '@/robotics/kinematics/kinematics';
import {
  buildFrontendIsaacLabConfigJson,
  runDeterministicTrainingEpisode,
  runPolicyGradientTrainingDemo,
  type RlTrainingSummary,
  type TrainingEpisodeResult,
  type TrainingTaskId,
} from '@/robotics/training/trainingRunner';
import { triggerTextDownload } from '@/services/telemetryExport';
import { useSimulationStore } from '@/stores/useSimulationStore';
import { useRobotStore } from '@/stores/useRobotStore';
import { useTelemetryStore } from '@/stores/useTelemetryStore';
import { ActionButton, CompactSlider, SectionHeader, StatRow } from '@/components/ui/EngineeringControls';
import type { TrialResult } from '@/types/robotics';

const TASK_OPTIONS: { id: TrainingTaskId; label: string }[] = [
  { id: 'standing_balance', label: 'Maintain Standing Posture' },
  { id: 'reach_target', label: 'Reach Target' },
  { id: 'track_moving_target', label: 'Track Moving Target' },
  { id: 'object_grasping', label: 'Object Grasping' },
  { id: 'manipulate_object', label: 'Manipulate Object' },
];

export function TrainingLabModule() {
  const trainingResults = useSimulationStore((s) => s.trainingResults);
  const playgroundObjects = useSimulationStore((s) => s.playgroundObjects);
  const addTrainingResults = useSimulationStore((s) => s.addTrainingResults);
  const clearTrainingResults = useSimulationStore((s) => s.clearTrainingResults);
  const setPose = useRobotStore((s) => s.setPose);

  const [selectedTask, setSelectedTask] = useState<TrainingTaskId>('reach_target');
  const [arm, setArm] = useState<'left' | 'right'>('right');
  const [target, setTarget] = useState<[number, number, number]>([-0.24, 0.92, 0.45]);
  const [maxIterations, setMaxIterations] = useState(60);
  const [includeWaist, setIncludeWaist] = useState(true);
  const [lastEpisode, setLastEpisode] = useState<TrainingEpisodeResult | null>(null);
  const [rlSummary, setRlSummary] = useState<RlTrainingSummary | null>(null);

  const runEpisode = () => {
    const ep = runDeterministicTrainingEpisode(selectedTask, {
      arm,
      target,
      damping: 0.05,
      stepSize: 0.75,
      includeWaist,
      sceneObjects: playgroundObjects,
    });
    setLastEpisode(ep);
    setPose(ep.finalPose);
    useTelemetryStore
      .getState()
      .logEvent(
        ep.completed ? 'success' : 'warn',
        'TRAINING',
        `Episode "${ep.taskLabel}" finished: return=${ep.totalReward}, err=${(ep.finalErrorMeters * 100).toFixed(2)} cm, falls=${ep.falls}.`,
      );
  };

  const runParameterSweep = () => {
    const dampings = [0.02, 0.05, 0.1, 0.2];
    const stepSizes = [0.45, 0.75, 0.95];
    const basePose = createNeutralPose();
    const newResults: TrialResult[] = [];
    let bestResult: { pose: Record<string, number>; err: number } | null = null;
    let idx = trainingResults.length;

    for (const damping of dampings) {
      for (const stepSize of stepSizes) {
        const t0 = performance.now();
        const res = solveArmInverseKinematics({
          arm,
          target,
          initialPose: basePose,
          damping,
          stepSize,
          maxIterations,
          toleranceMeters: 0.015,
          includeWaist,
        });
        const elapsedMs = Math.max(0.05, performance.now() - t0);

        if (!bestResult || res.errorMeters < bestResult.err) {
          bestResult = { pose: res.pose, err: res.errorMeters };
        }

        newResults.push({
          id: `trial_${Date.now()}_${idx}`,
          trialIndex: idx + 1,
          taskName: `${arm.toUpperCase()} Reach`,
          targetPosition: [...target],
          damping,
          stepSize,
          maxIterations,
          completed: res.converged,
          finalErrorMeters: res.errorMeters,
          executionTimeMs: elapsedMs,
          iterationsUsed: res.iterationsUsed,
        });
        idx++;
      }
    }

    addTrainingResults(newResults);
    if (bestResult) {
      setPose(bestResult.pose);
    }
    useTelemetryStore
      .getState()
      .logEvent(
        'success',
        'TRAINING',
        `Completed ${newResults.length} real IK parameter-search trials (best err ${(bestResult?.err ?? 0) * 100 < 0.01 ? '<0.01' : ((bestResult?.err ?? 0) * 100).toFixed(2)} cm).`,
      );
  };

  const completedCount = trainingResults.filter((r) => r.completed).length;
  const bestTrial = trainingResults.reduce<TrialResult | null>(
    (best, r) => (!best || r.finalErrorMeters < best.finalErrorMeters ? r : best),
    null,
  );

  const chartData = trainingResults.slice(-16).map((r) => ({
    label: `λ${r.damping}/α${r.stepSize}`,
    errorCm: Number((r.finalErrorMeters * 100).toFixed(2)),
    iters: r.iterationsUsed,
  }));

  return (
    <div className="space-y-3">
      {/* Deterministic Episode Execution & Learning Tasks */}
      <div className="rounded border border-[#292F36] bg-[#171B20] p-2.5 space-y-2">
        <SectionHeader title="Training Tasks & Episode Runner" />
        <p className="text-[10px] text-[#929BA5]">
          Executes deterministic controllers & parameter grid search on real kinematics/constraints.
          Neural PPO/RL training runs externally via Gymnasium / MuJoCo / NVIDIA Isaac Lab schemas.
        </p>

        <select
          aria-label="Training Task"
          value={selectedTask}
          onChange={(e) => setSelectedTask(e.target.value as TrainingTaskId)}
          className="w-full rounded border border-[#292F36] bg-[#090B0D] px-2 py-1 text-[11px] text-[#F2F4F5]"
        >
          {TASK_OPTIONS.map((t) => (
            <option key={t.id} value={t.id}>
              {t.label}
            </option>
          ))}
        </select>

        <div className="flex flex-wrap gap-1.5">
          <ActionButton
            variant="primary"
            className="flex-1"
            onClick={runEpisode}
            data-testid="training-run-episode"
          >
            <Play className="h-3.5 w-3.5" /> Run Episode
          </ActionButton>
          <ActionButton
            onClick={() => {
              const summary = runPolicyGradientTrainingDemo(arm, target, 10, 6);
              setRlSummary(summary);
              setPose(summary.bestPose);
              useTelemetryStore
                .getState()
                .logEvent(
                  'success',
                  'TRAINING',
                  `RL Policy Optimization (10 epochs, 60 rollouts): final mean err ${summary.finalMeanErrorCm.toFixed(2)} cm, success ${summary.finalSuccessRatePct}%.`,
                );
            }}
            data-testid="training-run-rl"
            title="Run 10-epoch Advantage-Weighted Policy Gradient over FK rollouts"
          >
            <Play className="h-3.5 w-3.5" /> Train Policy
          </ActionButton>
          <ActionButton
            onClick={() => {
              triggerTextDownload(
                `aura-isaac-lab-${selectedTask}.json`,
                buildFrontendIsaacLabConfigJson(selectedTask, target),
                'application/json',
              );
              useTelemetryStore.getState().logEvent('info', 'TRAINING', 'Exported Isaac Lab task schema JSON.');
            }}
            title="Export Isaac Lab & Gymnasium JSON Config"
          >
            <Download className="h-3.5 w-3.5" /> Isaac Config
          </ActionButton>
        </div>

        {rlSummary && (
          <div className="space-y-1.5 border-t border-[#292F36] pt-2">
            <SectionHeader title="RL Policy Rollouts (60 Episodes)" />
            <StatRow label="Final Mean Error" value={`${rlSummary.finalMeanErrorCm.toFixed(2)} cm`} />
            <StatRow label="Policy Success Rate" value={`${rlSummary.finalSuccessRatePct}%`} accent="green" />
            <div className="h-28 w-full pt-1">
              <ResponsiveContainer width="100%" height="100%">
                <LineChart data={rlSummary.epochs}>
                  <CartesianGrid stroke="#292F36" strokeDasharray="3 3" />
                  <XAxis dataKey="epoch" tick={{ fill: '#929BA5', fontSize: 9 }} />
                  <YAxis tick={{ fill: '#929BA5', fontSize: 9 }} />
                  <Tooltip
                    contentStyle={{
                      backgroundColor: '#111418',
                      borderColor: '#292F36',
                      fontSize: '10px',
                    }}
                  />
                  <Line
                    type="monotone"
                    dataKey="meanReward"
                    stroke="#38BDF8"
                    dot={false}
                    strokeWidth={1.6}
                    isAnimationActive={false}
                  />
                </LineChart>
              </ResponsiveContainer>
            </div>
          </div>
        )}

        {lastEpisode && (
          <div className="space-y-1.5 border-t border-[#292F36] pt-2">
            <StatRow label="Task Completion" value={lastEpisode.completed ? 'PASS' : 'INCOMPLETE'} accent={lastEpisode.completed ? 'green' : 'amber'} />
            <StatRow label="Episode Duration" value={`${lastEpisode.durationMs.toFixed(2)} ms`} />
            <StatRow label="Final Target Error" value={`${(lastEpisode.finalErrorMeters * 100).toFixed(2)} cm`} />
            <StatRow label="Falls / Collisions" value={`${lastEpisode.falls} / ${lastEpisode.collisions}`} />
            <StatRow label="Cumulative Return" value={lastEpisode.totalReward.toFixed(2)} accent="green" />
            <div className="h-32 w-full pt-1">
              <ResponsiveContainer width="100%" height="100%">
                <LineChart data={lastEpisode.rewardHistory}>
                  <CartesianGrid stroke="#292F36" strokeDasharray="3 3" />
                  <XAxis dataKey="step" tick={{ fill: '#929BA5', fontSize: 9 }} />
                  <YAxis tick={{ fill: '#929BA5', fontSize: 9 }} />
                  <Tooltip
                    contentStyle={{
                      backgroundColor: '#111418',
                      borderColor: '#292F36',
                      fontSize: '10px',
                    }}
                  />
                  <Line
                    type="monotone"
                    dataKey="reward"
                    stroke="#76E34D"
                    dot={false}
                    strokeWidth={1.6}
                    isAnimationActive={false}
                  />
                </LineChart>
              </ResponsiveContainer>
            </div>
          </div>
        )}
      </div>

      <div className="rounded border border-[#292F36] bg-[#171B20] p-2.5 space-y-2">
        <SectionHeader title="Reach Parameter Search & Trials" />

        <div className="grid grid-cols-2 gap-1.5">
          {(['left', 'right'] as const).map((side) => (
            <button
              key={side}
              type="button"
              onClick={() => {
                setArm(side);
                setTarget([side === 'left' ? 0.24 : -0.24, 0.92, 0.45]);
              }}
              className={`rounded border px-2 py-1 text-[11px] capitalize ${
                arm === side
                  ? 'border-[#76E34D] bg-[#76E34D]/15 text-[#76E34D] font-medium'
                  : 'border-[#292F36] bg-[#111418] text-[#929BA5]'
              }`}
            >
              {side} Arm Task
            </button>
          ))}
        </div>

        <CompactSlider
          label="Target X"
          value={target[0]}
          min={-0.65}
          max={0.65}
          step={0.01}
          unit="m"
          onChange={(x) => setTarget([x, target[1], target[2]])}
        />
        <CompactSlider
          label="Target Y"
          value={target[1]}
          min={0.4}
          max={1.7}
          step={0.01}
          unit="m"
          onChange={(y) => setTarget([target[0], y, target[2]])}
        />
        <CompactSlider
          label="Target Z"
          value={target[2]}
          min={0.05}
          max={0.7}
          step={0.01}
          unit="m"
          onChange={(z) => setTarget([target[0], target[1], z])}
        />
        <CompactSlider
          label="Max Solver Iters"
          value={maxIterations}
          min={15}
          max={150}
          step={5}
          precision={0}
          onChange={(v) => setMaxIterations(v)}
        />

        <label className="flex items-center gap-2 text-[11px] text-[#929BA5] cursor-pointer">
          <input
            type="checkbox"
            checked={includeWaist}
            onChange={(e) => setIncludeWaist(e.target.checked)}
            className="accent-[#76E34D]"
          />
          Enable Waist Participation
        </label>

        <div className="flex gap-1.5">
          <ActionButton
            variant="primary"
            className="flex-1"
            onClick={runParameterSweep}
            data-testid="training-run-sweep"
          >
            <Play className="h-3.5 w-3.5" /> Run 12-Trial Sweep
          </ActionButton>
          <ActionButton onClick={clearTrainingResults} title="Clear recorded trials">
            <Trash2 className="h-3.5 w-3.5" />
          </ActionButton>
        </div>
      </div>

      {/* Real Trial Summary */}
      <div className="rounded border border-[#292F36] bg-[#171B20] p-2.5">
        <SectionHeader title="Measured Trial Summary" />
        <StatRow label="Completed Trials" value={`${completedCount} / ${trainingResults.length}`} />
        <StatRow
          label="Best Residual Error"
          value={bestTrial ? `${(bestTrial.finalErrorMeters * 100).toFixed(2)} cm` : 'N/A'}
          accent={bestTrial?.completed ? 'green' : 'default'}
        />
        <StatRow
          label="Optimal Params"
          value={bestTrial ? `λ=${bestTrial.damping}, α=${bestTrial.stepSize}` : 'N/A'}
        />
        <StatRow label="RL Policy Engine" value="External (MuJoCo / Isaac Lab Ready)" />
      </div>

      {/* Real Results Chart */}
      {chartData.length > 0 && (
        <div className="rounded border border-[#292F36] bg-[#171B20] p-2.5">
          <SectionHeader title="Trial Error Comparison (cm)" />
          <div className="h-44 w-full">
            <ResponsiveContainer width="100%" height="100%">
              <BarChart data={chartData}>
                <CartesianGrid stroke="#292F36" strokeDasharray="3 3" />
                <XAxis dataKey="label" tick={{ fill: '#929BA5', fontSize: 9 }} />
                <YAxis tick={{ fill: '#929BA5', fontSize: 10 }} />
                <Tooltip
                  contentStyle={{
                    backgroundColor: '#111418',
                    borderColor: '#292F36',
                    fontSize: '11px',
                  }}
                />
                <Bar dataKey="errorCm" fill="#76E34D" radius={[2, 2, 0, 0]} isAnimationActive={false} />
              </BarChart>
            </ResponsiveContainer>
          </div>
        </div>
      )}
    </div>
  );
}
