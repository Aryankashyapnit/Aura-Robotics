import { useRef, useState } from 'react';
import {
  AlertTriangle,
  CheckCircle2,
  Mic,
  MicOff,
  OctagonAlert,
  Play,
  RotateCcw,
  Send,
  ShieldX,
  Volume2,
  VolumeX,
} from 'lucide-react';
import { useMissionExecutorStore } from '@/robotics/mission/missionExecutor';
import { validateStructuredLlmAction } from '@/robotics/mission/commandPipeline';
import { useManipulationStore } from '@/robotics/manipulation/manipulationController';
import { useTelemetryStore } from '@/stores/useTelemetryStore';
import {
  isSpeechRecognitionSupported,
  speakStatus,
  startVoiceRecognition,
} from '@/services/voiceControl';
import { ActionButton, SectionHeader, StatRow } from '@/components/ui/EngineeringControls';

const QUICK_COMMANDS = [
  'Walk forward',
  'Turn left',
  'Go to workstation two',
  'Pick up the red cube and place it in the container',
  'Return to the charging station',
  'Look at the red cube',
  'Return to the starting position',
  'Squat',
  'Sit on the bench',
  'Wave',
  'Stop',
  'Reset simulation',
];

export function MissionControlModule() {
  const [input, setInput] = useState('');
  const [llmSchemaInput, setLlmSchemaInput] = useState('');
  const [schemaValidationMsg, setSchemaValidationMsg] = useState<string | null>(null);
  const [listening, setListening] = useState(false);
  const [voiceFeedback, setVoiceFeedback] = useState(true);
  const [voiceError, setVoiceError] = useState<string | null>(null);
  const stopVoiceRef = useRef<(() => void) | null>(null);
  const speechSupported = isSpeechRecognitionSupported();

  const taskState = useMissionExecutorStore((s) => s.taskState);
  const currentAction = useMissionExecutorStore((s) => s.currentAction);
  const progressPct = useMissionExecutorStore((s) => s.progressPct);
  const failureReason = useMissionExecutorStore((s) => s.failureReason);
  const queue = useMissionExecutorStore((s) => s.queue);
  const history = useMissionExecutorStore((s) => s.history);
  const lastCommand = useMissionExecutorStore((s) => s.lastCommand);

  const submitCommand = useMissionExecutorStore((s) => s.submitCommand);
  const retryLastCommand = useMissionExecutorStore((s) => s.retryLastCommand);
  const stopMissionQueue = useMissionExecutorStore((s) => s.stopMissionQueue);
  const manip = useManipulationStore();

  const handleSubmit = (cmdText: string) => {
    const trimmed = cmdText.trim();
    if (!trimmed) return;
    const reports = submitCommand(trimmed);
    if (reports[0]?.message) {
      speakStatus(reports[0].message, voiceFeedback);
    }
    setInput('');
  };

  const toggleVoice = () => {
    if (listening) {
      stopVoiceRef.current?.();
      stopVoiceRef.current = null;
      setListening(false);
      return;
    }
    setVoiceError(null);
    setListening(true);
    stopVoiceRef.current = startVoiceRecognition(
      (transcript) => {
        setInput(transcript);
        handleSubmit(transcript);
      },
      (errMsg) => setVoiceError(errMsg),
      () => {
        setListening(false);
        stopVoiceRef.current = null;
      },
    );
  };

  return (
    <div className="space-y-3">
      <div className="rounded border border-[#292F36] bg-[#171B20] p-2.5 space-y-2">
        <SectionHeader title="Autonomous Mission Control" />
        <div className="rounded bg-[#090B0D] px-2 py-1.5 font-mono text-[10px] text-[#929BA5]">
          Command → Intent → Perception → Planning → State Machine → Verification
        </div>

        <form
          onSubmit={(e) => {
            e.preventDefault();
            handleSubmit(input);
          }}
          className="flex gap-1.5"
        >
          <input
            type="text"
            value={input}
            onChange={(e) => setInput(e.target.value)}
            placeholder="e.g. Pick up the red cube and place it in the container"
            aria-label="Natural language robot command"
            data-testid="mission-command-input"
            className="flex-1 min-w-0 rounded border border-[#292F36] bg-[#090B0D] px-2.5 py-1.5 text-xs text-[#F2F4F5]"
          />
          <ActionButton type="submit" variant="primary" data-testid="mission-command-submit">
            <Send className="h-3.5 w-3.5" /> Run
          </ActionButton>
          <ActionButton
            type="button"
            variant={listening ? 'danger' : 'secondary'}
            data-testid="voice-mic-btn"
            title={speechSupported ? 'Voice Command (Web Speech API)' : 'SpeechRecognition unavailable in this browser'}
            onClick={toggleVoice}
          >
            {listening ? <MicOff className="h-3.5 w-3.5" /> : <Mic className="h-3.5 w-3.5" />}
          </ActionButton>
          <ActionButton
            type="button"
            data-testid="voice-tts-btn"
            title={voiceFeedback ? 'Mute Spoken Feedback' : 'Enable Spoken Feedback'}
            onClick={() => setVoiceFeedback((v) => !v)}
          >
            {voiceFeedback ? <Volume2 className="h-3.5 w-3.5" /> : <VolumeX className="h-3.5 w-3.5" />}
          </ActionButton>
        </form>

        {voiceError && (
          <div className="rounded border border-[#F5B942]/40 bg-[#F5B942]/10 px-2 py-1 text-[10px] text-[#F5B942]">
            {voiceError}
          </div>
        )}

        <ActionButton
          variant="primary"
          className="w-full"
          data-testid="autonomous-mission-btn"
          onClick={() => handleSubmit('Run autonomous mission')}
        >
          <Play className="h-3.5 w-3.5" /> Autonomous Pick-Place-Return Mission
        </ActionButton>

        <div className="space-y-1">
          <div className="font-mono text-[10px] text-[#929BA5]">SUPPORTED MISSION COMMANDS</div>
          <div className="flex flex-wrap gap-1">
            {QUICK_COMMANDS.map((cmd) => (
              <button
                key={cmd}
                type="button"
                onClick={() => handleSubmit(cmd)}
                className="rounded border border-[#292F36] bg-[#111418] px-2 py-1 text-[10px] text-[#F2F4F5] hover:border-[#76E34D]/60"
              >
                {cmd}
              </button>
            ))}
          </div>
        </div>
      </div>

      {/* Autonomous Task State Machine & Queue */}
      <div className="rounded border border-[#292F36] bg-[#171B20] p-2.5 space-y-2">
        <SectionHeader
          title="Task State Machine & Queue"
          right={
            <span
              className={`font-mono text-[10px] font-semibold ${
                taskState === 'SUCCEEDED'
                  ? 'text-[#76E34D]'
                  : taskState === 'FAILED' || taskState === 'STOPPED'
                    ? 'text-[#EF5350]'
                    : 'text-[#F5B942]'
              }`}
            >
              {taskState}
            </span>
          }
        />

        <div className="h-1.5 w-full overflow-hidden rounded bg-[#090B0D]">
          <div
            className={`h-full transition-[width] duration-150 ${
              taskState === 'FAILED' || taskState === 'STOPPED' ? 'bg-[#EF5350]' : 'bg-[#76E34D]'
            }`}
            style={{ width: `${progressPct}%` }}
          />
        </div>

        <StatRow label="Current Action" value={currentAction} />
        {manip.phase !== 'idle' && (
          <StatRow label="Manipulation Phase" value={`${manip.phase.toUpperCase()} (${manip.progressPct}%)`} />
        )}
        {failureReason && (
          <div className="rounded border border-[#EF5350]/60 bg-[#EF5350]/10 p-1.5 text-[10px] text-[#EF5350]">
            {failureReason}
          </div>
        )}

        <div className="flex gap-1.5">
          <ActionButton
            className="flex-1"
            disabled={!lastCommand}
            onClick={retryLastCommand}
            data-testid="mission-retry-btn"
          >
            <RotateCcw className="h-3 w-3" /> Retry
          </ActionButton>
          <ActionButton
            variant="danger"
            className="flex-1"
            onClick={stopMissionQueue}
            data-testid="mission-stop-btn"
          >
            <OctagonAlert className="h-3 w-3" /> Stop Immediately
          </ActionButton>
        </div>

        {queue.length > 0 && (
          <div className="max-h-28 overflow-y-auto space-y-1 border-t border-[#292F36] pt-1.5">
            {queue.map((q) => (
              <div
                key={q.id}
                className="flex items-center justify-between rounded border border-[#292F36]/60 bg-[#111418] px-2 py-1 text-[10px]"
              >
                <span className="truncate text-[#F2F4F5]">{q.plan.label}</span>
                <span
                  className={`font-mono uppercase ${
                    q.status === 'succeeded'
                      ? 'text-[#76E34D]'
                      : q.status === 'failed'
                        ? 'text-[#EF5350]'
                        : 'text-[#F5B942]'
                  }`}
                >
                  {q.status}
                </span>
              </div>
            ))}
          </div>
        )}
      </div>

      {/* Execution Pipeline Trace */}
      <div className="rounded border border-[#292F36] bg-[#171B20] p-2.5 space-y-2">
        <SectionHeader title={`Execution Log (${history.length})`} />
        {history.length === 0 ? (
          <div className="text-[11px] text-[#929BA5]">
            Issue a command above to inspect intent parsing, scene validation, and task completion.
          </div>
        ) : (
          <div className="max-h-56 overflow-y-auto space-y-2">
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

      {/* Schema-Guarded LLM Action Adapter Test */}
      <div className="rounded border border-[#292F36] bg-[#171B20] p-2.5 space-y-1.5">
        <SectionHeader title="Structured LLM Action Validator" />
        <div className="flex gap-1">
          <input
            type="text"
            value={llmSchemaInput}
            onChange={(e) => setLlmSchemaInput(e.target.value)}
            placeholder='{"kind":"play_clip","label":"Wave","clipId":"clip_wave"}'
            className="flex-1 min-w-0 rounded border border-[#292F36] bg-[#090B0D] px-2 py-1 font-mono text-[10px] text-[#F2F4F5]"
          />
          <ActionButton
            onClick={() => {
              try {
                const parsed = JSON.parse(llmSchemaInput);
                const res = validateStructuredLlmAction(parsed);
                if (!res.ok) {
                  setSchemaValidationMsg(`Rejected: ${res.error}`);
                } else {
                  setSchemaValidationMsg(`Validated structured action: ${res.action.label}`);
                  useTelemetryStore.getState().logEvent('success', 'MISSION', `Validated LLM JSON: ${res.action.label}`);
                }
              } catch {
                setSchemaValidationMsg('Invalid JSON payload.');
              }
            }}
          >
            Validate
          </ActionButton>
        </div>
        {schemaValidationMsg && <div className="text-[10px] text-[#929BA5]">{schemaValidationMsg}</div>}
        <p className="text-[10px] text-[#929BA5]">
          Deterministic rule parser runs locally; optional external LLM adapters must output Zod-validated
          structured robot actions only (never executable code or frontend API keys).
        </p>
      </div>
    </div>
  );
}
