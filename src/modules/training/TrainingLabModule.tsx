import { useEffect, useState } from 'react';
import { Download, Pause, Play, Square, Trash2 } from 'lucide-react';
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
import {
  deploySb3Policy,
  evaluateSb3Policy,
  fetchSb3Status,
  pauseSb3Training,
  resumeSb3Training,
  startSb3Training,
  stopSb3Training,
  type Sb3TaskId,
  type Sb3TrainingStatus,
} from '@/services/sb3Client';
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
  const backendStatus = useSimulationStore((s) => s.backendStatus);
  const [rlSummary, setRlSummary] = useState<RlTrainingSummary | null>(null);
  const [sb3Task, setSb3Task] = useState<Sb3TaskId>('standing_balance');
  const [sb3Timesteps, setSb3Timesteps] = useState(1024);
  const [sb3Lr, setSb3Lr] = useState(0.0003);
  const [sb3Batch, setSb3Batch] = useState(64);
  const [sb3Seed, setSb3Seed] = useState(42);
  const [calcBudget, setCalcBudget] = useState(100_000);
  const [calcThroughput, setCalcThroughput] = useState(125);
  const [sb3Status, setSb3Status] = useState<Sb3TrainingStatus | null>(null);
  const [sb3Online, setSb3Online] = useState<boolean>(false);
  const [sb3Notice, setSb3Notice] = useState<string | null>(null);

  const pollSb3Status = async () => {
    try {
      const st = await fetchSb3Status();
      setSb3Status(st);
      setSb3Online(true);
      setSb3Notice(null);
    } catch {
      setSb3Online(false);
      setSb3Notice('Python SB3 server not reachable at http://127.0.0.1:8765');
    }
  };

  useEffect(() => {
    if (backendStatus !== 'connected' && !sb3Online) return;
    let active = true;
    const tick = async () => {
      try {
        const st = await fetchSb3Status();
        if (!active) return;
        setSb3Status(st);
        setSb3Online(true);
      } catch {
        if (!active) return;
        setSb3Online(false);
      }
    };
    void tick();
    const timer = window.setInterval(() => {
      void tick();
    }, 1500);
    return () => {
      active = false;
      window.clearInterval(timer);
    };
  }, [backendStatus, sb3Online]);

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
      {/* Python MuJoCo Stable-Baselines3 PPO Backend */}
      <div className="rounded border border-[#292F36] bg-[#171B20] p-2.5 space-y-2">
        <SectionHeader
          title="MuJoCo SB3 PPO Training"
          right={
            <div className="flex items-center gap-1.5">
              {!sb3Online && (
                <button
                  type="button"
                  data-testid="sb3-connect-btn"
                  onClick={() => void pollSb3Status()}
                  className="rounded border border-[#292F36] bg-[#111418] px-1.5 py-0.5 font-mono text-[9px] text-[#76E34D] hover:border-[#76E34D]/60"
                >
                  Connect
                </button>
              )}
              <span className={`font-mono text-[10px] ${sb3Online ? 'text-[#76E34D]' : 'text-[#929BA5]'}`}>
                {sb3Online ? sb3Status?.status.toUpperCase() ?? 'ONLINE' : 'OFFLINE'}
              </span>
            </div>
          }
        />
        <select
          aria-label="SB3 PPO Task"
          value={sb3Task}
          onChange={(e) => setSb3Task(e.target.value as Sb3TaskId)}
          className="w-full rounded border border-[#292F36] bg-[#090B0D] px-2 py-1 text-[11px] text-[#F2F4F5]"
        >
          <option value="standing_balance">Standing Balance (30s MuJoCo)</option>
          <option value="controlled_stepping">Walking / Controlled Stepping</option>
          <option value="arm_reaching">Arm Reaching (Target Tracking)</option>
          <option value="object_grasping">Object Grasping</option>
        </select>

        <div className="grid grid-cols-2 gap-1.5 font-mono text-[10px] text-[#929BA5]">
          <label className="flex flex-col gap-0.5">
            <span>Steps</span>
            <input
              type="number"
              min={128}
              step={128}
              value={sb3Timesteps}
              onChange={(e) => setSb3Timesteps(Number(e.target.value) || 1024)}
              className="rounded border border-[#292F36] bg-[#090B0D] px-1.5 py-0.5 text-[#F2F4F5]"
            />
          </label>
          <label className="flex flex-col gap-0.5">
            <span>Batch Size</span>
            <input
              type="number"
              min={16}
              step={16}
              value={sb3Batch}
              onChange={(e) => setSb3Batch(Number(e.target.value) || 64)}
              className="rounded border border-[#292F36] bg-[#090B0D] px-1.5 py-0.5 text-[#F2F4F5]"
            />
          </label>
          <label className="flex flex-col gap-0.5">
            <span>LR</span>
            <input
              type="number"
              step={0.0001}
              value={sb3Lr}
              onChange={(e) => setSb3Lr(Number(e.target.value) || 0.0003)}
              className="rounded border border-[#292F36] bg-[#090B0D] px-1.5 py-0.5 text-[#F2F4F5]"
            />
          </label>
          <label className="flex flex-col gap-0.5">
            <span>Seed</span>
            <input
              type="number"
              value={sb3Seed}
              onChange={(e) => setSb3Seed(Number(e.target.value) || 42)}
              className="rounded border border-[#292F36] bg-[#090B0D] px-1.5 py-0.5 text-[#F2F4F5]"
            />
          </label>
        </div>

        {/* AI Training Time Calculator */}
        <div className="rounded border border-[#292F36]/80 bg-[#111418] p-2 space-y-1.5">
          <div className="flex items-center justify-between font-mono text-[10px]">
            <span className="text-[#929BA5]">TRAINING TIME CALCULATOR</span>
            <span className="text-[#76E34D]">
              {(() => {
                const sec = Math.round(calcBudget / Math.max(1, calcThroughput));
                const h = Math.floor(sec / 3600);
                const m = Math.floor((sec % 3600) / 60);
                const s = sec % 60;
                return h > 0 ? `${h}h ${m}m ${s}s` : m > 0 ? `${m}m ${s}s` : `${s}s`;
              })()}
            </span>
          </div>
          <select
            aria-label="Training Budget"
            value={calcBudget}
            onChange={(e) => {
              const b = Number(e.target.value);
              setCalcBudget(b);
              setSb3Timesteps(b);
            }}
            className="w-full rounded border border-[#292F36] bg-[#090B0D] px-1.5 py-1 text-[10px] text-[#F2F4F5]"
          >
            <option value={10000}>10,000 steps — Debugging</option>
            <option value={50000}>50,000 steps — Initial learning</option>
            <option value={100000}>100,000 steps — Preliminary training</option>
            <option value={500000}>500,000 steps — Extended training</option>
            <option value={1000000}>1,000,000 steps — Advanced training</option>
            <option value={5000000}>5,000,000 steps — Long experiment</option>
          </select>
          <CompactSlider
            label="Effective steps/sec"
            value={calcThroughput}
            min={25}
            max={500}
            step={25}
            unit="sps"
            onChange={setCalcThroughput}
          />
        </div>

        <div className="flex flex-wrap gap-1">
          <ActionButton
            variant="primary"
            disabled={!sb3Online}
            data-testid="sb3-start-btn"
            onClick={async () => {
              try {
                const st = await startSb3Training({
                  task: sb3Task,
                  total_timesteps: sb3Timesteps,
                  learning_rate: sb3Lr,
                  batch_size: sb3Batch,
                  seed: sb3Seed,
                  max_steps: 128,
                });
                setSb3Status(st);
                setSb3Notice(null);
              } catch (e) {
                setSb3Notice(String(e));
              }
            }}
          >
            <Play className="h-3 w-3" /> Start
          </ActionButton>
          <ActionButton
            disabled={!sb3Online || sb3Status?.status !== 'training'}
            onClick={async () => setSb3Status(await pauseSb3Training())}
          >
            <Pause className="h-3 w-3" /> Pause
          </ActionButton>
          <ActionButton
            disabled={!sb3Online || sb3Status?.status !== 'paused'}
            onClick={async () => setSb3Status(await resumeSb3Training())}
          >
            Resume
          </ActionButton>
          <ActionButton
            variant="danger"
            disabled={!sb3Online}
            onClick={async () => setSb3Status(await stopSb3Training())}
          >
            <Square className="h-3 w-3" /> Stop
          </ActionButton>
          <ActionButton
            disabled={!sb3Online}
            onClick={async () => {
              const res = await evaluateSb3Policy({ task: sb3Task, n_episodes: 3 });
              setSb3Notice(
                res.ok
                  ? `Eval: reward=${res.evalMeanReward}, success=${Math.round((res.evalSuccessRate ?? 0) * 100)}%`
                  : res.error ?? 'Eval failed',
              );
              setSb3Status(await fetchSb3Status());
            }}
          >
            Eval
          </ActionButton>
          <ActionButton
            disabled={!sb3Online}
            onClick={async () => {
              const res = await deploySb3Policy({ task: sb3Task });
              setSb3Notice(res.ok ? `Deployed ${sb3Task} policy to MuJoCo` : res.error ?? 'Deploy failed');
            }}
          >
            Deploy
          </ActionButton>
          <ActionButton
            disabled={!sb3Status}
            onClick={() => {
              if (sb3Status) {
                triggerTextDownload(
                  `aura-sb3-${sb3Status.task}.json`,
                  JSON.stringify(sb3Status, null, 2),
                  'application/json',
                );
              }
            }}
          >
            <Download className="h-3 w-3" />
          </ActionButton>
        </div>

        {sb3Notice && <div className="text-[10px] text-[#76E34D]">{sb3Notice}</div>}
        {!sb3Online && (
          <div className="text-[10px] text-[#929BA5]">
            Start Python backend (<code className="text-[#F2F4F5]">uvicorn backend.api.server:app --port 8765</code>) for live SB3 PPO runs.
          </div>
        )}
        {sb3Status && (
          <div className="space-y-0.5 border-t border-[#292F36] pt-1.5">
            <StatRow label="Episodes / Steps" value={`${sb3Status.episodeCount} ep · ${sb3Status.timesteps}/${sb3Status.targetTimesteps}`} />
            <StatRow label="Mean Reward / EpLen" value={`${sb3Status.meanReward} · ${sb3Status.meanEpLen}`} accent="green" />
            <StatRow label="Falls / CPU / RAM" value={`${sb3Status.fallCount} · ${sb3Status.cpuPercent}% · ${sb3Status.ramMb}MB`} />
            {sb3Status.evalSuccessRate !== null && (
              <StatRow label="Eval Success Rate" value={`${Math.round(sb3Status.evalSuccessRate * 100)}%`} accent="green" />
            )}
          </div>
        )}
      </div>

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
