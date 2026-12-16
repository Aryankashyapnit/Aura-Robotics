import { useState } from 'react';
import { Play, Trash2 } from 'lucide-react';
import { Bar, BarChart, CartesianGrid, ResponsiveContainer, Tooltip, XAxis, YAxis } from 'recharts';
import { createNeutralPose } from '@/robotics/joints/jointConfig';
import { solveArmInverseKinematics } from '@/robotics/kinematics/kinematics';
import { useSimulationStore } from '@/stores/useSimulationStore';
import { useRobotStore } from '@/stores/useRobotStore';
import { useTelemetryStore } from '@/stores/useTelemetryStore';
import { ActionButton, CompactSlider, SectionHeader, StatRow } from '@/components/ui/EngineeringControls';
import type { TrialResult } from '@/types/robotics';

export function TrainingLabModule() {
  const trainingResults = useSimulationStore((s) => s.trainingResults);
  const addTrainingResults = useSimulationStore((s) => s.addTrainingResults);
  const clearTrainingResults = useSimulationStore((s) => s.clearTrainingResults);
  const setPose = useRobotStore((s) => s.setPose);

  const [arm, setArm] = useState<'left' | 'right'>('right');
  const [target, setTarget] = useState<[number, number, number]>([-0.24, 0.92, 0.45]);
  const [maxIterations, setMaxIterations] = useState(60);
  const [includeWaist, setIncludeWaist] = useState(true);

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
      <div className="rounded border border-[#292F36] bg-[#171B20] p-2.5 space-y-2">
        <SectionHeader title="Reach Parameter Search & Trials" />
        <p className="text-[10px] text-[#929BA5]">
          Runs repeated deterministic IK reaching trials across damping (λ) and step-size (α)
          combinations, recording real solver error and latency. Reinforcement learning (MuJoCo /
          Gymnasium / Isaac Lab) is external and not active in-browser.
        </p>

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
                <Bar dataKey="errorCm" name="Error (cm)" fill="#76E34D" radius={[2, 2, 0, 0]} isAnimationActive={false} />
              </BarChart>
            </ResponsiveContainer>
          </div>
        </div>
      )}
    </div>
  );
}
