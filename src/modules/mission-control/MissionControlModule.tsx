import { useState } from 'react';
import { AlertTriangle, CheckCircle2, Send, ShieldX } from 'lucide-react';
import { planMissionCommand, type CommandExecutionReport } from '@/robotics/mission/commandPipeline';
import { getLivePlaygroundObjects } from '@/robotics/model/liveFrameState';
import { useRobotStore } from '@/stores/useRobotStore';
import { useSimulationStore } from '@/stores/useSimulationStore';
import { useTelemetryStore } from '@/stores/useTelemetryStore';
import { ActionButton, SectionHeader } from '@/components/ui/EngineeringControls';

const QUICK_COMMANDS = [
  'Raise your right hand',
  'Look left',
  'Wave',
  'Stand upright',
  'Reach toward the red cube',
  'Return to neutral position',
  'Stop',
  'Reset simulation',
];

export function MissionControlModule() {
  const [input, setInput] = useState('');
  const [history, setHistory] = useState<CommandExecutionReport[]>([]);

  const executeCommand = (cmdText: string) => {
    const trimmed = cmdText.trim();
    if (!trimmed) return;

    const robotState = useRobotStore.getState();
    const simState = useSimulationStore.getState();

    const report = planMissionCommand(
      trimmed,
      robotState.targetAngles,
      getLivePlaygroundObjects(simState.playgroundObjects),
    );

    if (report.status === 'executed' && report.plan) {
      if (report.plan.kind === 'stop') {
        simState.emergencyStop();
        useTelemetryStore.getState().logEvent('warn', 'MISSION', report.message);
      } else if (report.plan.kind === 'reset') {
        simState.resetSimulation();
        robotState.resetToNeutral();
        useTelemetryStore.getState().logEvent('info', 'MISSION', report.message);
      } else if (report.plan.kind === 'apply_pose' && report.plan.targetPose) {
        if (simState.emergencyStopped) simState.clearEmergencyStop();
        simState.setClipPlaying(false);
        robotState.setPose(report.plan.targetPose);
        if (report.plan.targetCoordinates) {
          robotState.setIkConfig({
            target: report.plan.targetCoordinates,
            lastErrorMeters: report.plan.ikErrorMeters ?? 0,
            converged: (report.plan.ikErrorMeters ?? 0) <= 0.02,
          });
        }
        useTelemetryStore.getState().logEvent('success', 'MISSION', report.message);
      } else if (report.plan.kind === 'play_clip' && report.plan.clipId) {
        if (simState.emergencyStopped) simState.clearEmergencyStop();
        if (simState.simulationMode !== 'kinematic') simState.setSimulationMode('kinematic');
        simState.setActiveClip(report.plan.clipId);
        simState.setPlaybackTime(0);
        simState.setClipPlaying(true);
        useTelemetryStore.getState().logEvent('success', 'MISSION', report.message);
      }
    } else {
      useTelemetryStore.getState().logEvent('warn', 'MISSION', report.message);
    }

    setHistory((prev) => [report, ...prev].slice(0, 20));
    setInput('');
  };

  return (
    <div className="space-y-3">
      <div className="rounded border border-[#292F36] bg-[#171B20] p-2.5 space-y-2">
        <SectionHeader title="Validated Command Pipeline" />
        <div className="rounded bg-[#090B0D] px-2 py-1.5 font-mono text-[10px] text-[#929BA5]">
          Command → Intent Parser → Task Validator → Motion Planner → Robot Controller
        </div>

        <form
          onSubmit={(e) => {
            e.preventDefault();
            executeCommand(input);
          }}
          className="flex gap-1.5"
        >
          <input
            type="text"
            value={input}
            onChange={(e) => setInput(e.target.value)}
            placeholder="Enter robot command..."
            aria-label="Natural language robot command"
            data-testid="mission-command-input"
            className="flex-1 min-w-0 rounded border border-[#292F36] bg-[#090B0D] px-2.5 py-1.5 text-xs text-[#F2F4F5]"
          />
          <ActionButton type="submit" variant="primary" data-testid="mission-command-submit">
            <Send className="h-3.5 w-3.5" /> Run
          </ActionButton>
        </form>

        <div className="space-y-1">
          <div className="font-mono text-[10px] text-[#929BA5]">SUPPORTED QUICK COMMANDS</div>
          <div className="flex flex-wrap gap-1">
            {QUICK_COMMANDS.map((cmd) => (
              <button
                key={cmd}
                type="button"
                onClick={() => executeCommand(cmd)}
                className="rounded border border-[#292F36] bg-[#111418] px-2 py-1 text-[10px] text-[#F2F4F5] hover:border-[#76E34D]/60"
              >
                {cmd}
              </button>
            ))}
          </div>
        </div>
      </div>

      {/* Execution Pipeline Trace */}
      <div className="rounded border border-[#292F36] bg-[#171B20] p-2.5 space-y-2">
        <SectionHeader title={`Execution Log (${history.length})`} />
        {history.length === 0 ? (
          <div className="text-[11px] text-[#929BA5]">
            Issue a command above to inspect intent parsing, limit validation, and execution results.
          </div>
        ) : (
          <div className="max-h-80 overflow-y-auto space-y-2">
            {history.map((item, idx) => (
              <div
                key={`${item.intent.rawCommand}_${idx}`}
                data-testid={idx === 0 ? 'mission-latest-report' : undefined}
                className="rounded border border-[#292F36] bg-[#111418] p-2 space-y-1 text-[11px]"
              >
                <div className="flex items-center justify-between gap-2">
                  <span className="font-medium text-[#F2F4F5]">"{item.intent.rawCommand}"</span>
                  {item.status === 'executed' ? (
                    <span className="inline-flex items-center gap-1 font-mono text-[10px] text-[#76E34D]">
                      <CheckCircle2 className="h-3 w-3" /> EXECUTED
                    </span>
                  ) : item.status === 'rejected' ? (
                    <span className="inline-flex items-center gap-1 font-mono text-[10px] text-[#F5B942]">
                      <AlertTriangle className="h-3 w-3" /> REJECTED
                    </span>
                  ) : (
                    <span className="inline-flex items-center gap-1 font-mono text-[10px] text-[#EF5350]">
                      <ShieldX className="h-3 w-3" /> UNSUPPORTED
                    </span>
                  )}
                </div>

                <div className="font-mono text-[10px] text-[#929BA5]">
                  Intent: <span className="text-[#F2F4F5]">{item.intent.intent}</span> | Validator:{' '}
                  <span className={item.validation.valid ? 'text-[#76E34D]' : 'text-[#EF5350]'}>
                    {item.validation.valid ? 'PASS' : 'FAIL'}
                  </span>
                </div>
                <p className="text-[11px] text-[#929BA5]">{item.message}</p>
              </div>
            ))}
          </div>
        )}
      </div>

      <div className="rounded border border-[#292F36] bg-[#171B20] p-2 text-[10px] text-[#929BA5]">
        Uses deterministic local rule parsing & strict bounds checking. No LLM API keys are embedded
        in frontend code; optional backend LLM adapters must return validated structured actions only.
      </div>
    </div>
  );
}
