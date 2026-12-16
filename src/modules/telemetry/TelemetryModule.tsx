import { CircleDot, Download, Pause, Play, Trash2 } from 'lucide-react';
import {
  CartesianGrid,
  Line,
  LineChart,
  ResponsiveContainer,
  Tooltip,
  XAxis,
  YAxis,
} from 'recharts';
import { useTelemetryStore } from '@/stores/useTelemetryStore';
import { useRobotStore } from '@/stores/useRobotStore';
import { JOINT_MAP } from '@/robotics/joints/jointConfig';
import { formatTelemetryCsv, triggerTextDownload } from '@/services/telemetryExport';
import { ActionButton, SectionHeader, StatRow } from '@/components/ui/EngineeringControls';

export function TelemetryModule() {
  const samples = useTelemetryStore((s) => s.samples);
  const latest = useTelemetryStore((s) => s.latest);
  const paused = useTelemetryStore((s) => s.paused);
  const sessionRecording = useTelemetryStore((s) => s.sessionRecording);
  const recordedSamples = useTelemetryStore((s) => s.recordedSamples);

  const setPaused = useTelemetryStore((s) => s.setPaused);
  const clearHistory = useTelemetryStore((s) => s.clearHistory);
  const toggleSessionRecording = useTelemetryStore((s) => s.toggleSessionRecording);

  const selectedJointId = useRobotStore((s) => s.selectedJointId);
  const selectedJoint = JOINT_MAP[selectedJointId];

  const chartSamples = samples.slice(-90).map((s) => ({
    t: Number(s.simTime.toFixed(1)),
    angle: Number(s.activeJointAngleDeg.toFixed(2)),
    vel: Number(s.activeJointVelocityDeg.toFixed(1)),
    comY: Number(s.comY.toFixed(3)),
    handY: Number(s.rightHandY.toFixed(3)),
    fps: Number(s.fps.toFixed(1)),
  }));

  const handleExportCsv = () => {
    const source = recordedSamples.length > 0 ? recordedSamples : samples;
    const csv = formatTelemetryCsv(source);
    triggerTextDownload(`aura-telemetry-${Date.now()}.csv`, csv, 'text/csv;charset=utf-8');
    useTelemetryStore
      .getState()
      .logEvent('success', 'TELEMETRY', `Exported ${source.length} telemetry samples to CSV.`);
  };

  return (
    <div className="space-y-3">
      <div className="rounded border border-[#292F36] bg-[#171B20] p-2.5 space-y-2">
        <SectionHeader title="Telemetry Stream Controls" />
        <div className="grid grid-cols-2 gap-1.5">
          <ActionButton onClick={() => setPaused(!paused)}>
            {paused ? <Play className="h-3 w-3" /> : <Pause className="h-3 w-3" />}
            {paused ? 'Resume' : 'Pause'}
          </ActionButton>
          <ActionButton onClick={clearHistory}>
            <Trash2 className="h-3 w-3" /> Clear
          </ActionButton>
          <ActionButton
            variant={sessionRecording ? 'danger' : 'secondary'}
            onClick={toggleSessionRecording}
          >
            <CircleDot className="h-3 w-3" />
            {sessionRecording ? `Stop Rec (${recordedSamples.length})` : 'Record Session'}
          </ActionButton>
          <ActionButton
            variant="primary"
            disabled={samples.length === 0 && recordedSamples.length === 0}
            onClick={handleExportCsv}
            data-testid="telemetry-export-csv"
          >
            <Download className="h-3 w-3" />{' '}
            {recordedSamples.length > 0
              ? `Export Session (${recordedSamples.length})`
              : `Export CSV (${samples.length})`}
          </ActionButton>
        </div>
      </div>

      {/* Measured vs Conceptual Model Estimates vs N/A Physical Sensors */}
      <div className="rounded border border-[#292F36] bg-[#171B20] p-2.5">
        <SectionHeader title="Measured Sim vs N/A Hardware" />
        <StatRow label="Measured Render Rate" value={latest ? `${latest.fps.toFixed(1)} FPS` : 'N/A'} />
        <StatRow label="Measured Physics Step Rate" value={latest ? `${latest.physicsHz.toFixed(0)} Hz` : 'N/A'} />
        <StatRow
          label={`Joint (${selectedJoint?.label ?? selectedJointId})`}
          value={latest ? `${latest.activeJointAngleDeg.toFixed(2)}°` : 'N/A'}
          accent="green"
        />
        <StatRow
          label="Joint Velocity (Measured)"
          value={latest ? `${latest.activeJointVelocityDeg.toFixed(1)} °/s` : 'N/A'}
        />
        <StatRow
          label="PD Torque (Model Est.)"
          value={latest ? `${latest.activeJointTorqueEstNm.toFixed(2)} N·m` : 'N/A'}
          accent="amber"
        />
        <StatRow
          label="Right Hand EE"
          value={
            latest ? `${latest.rightHandX.toFixed(3)}, ${latest.rightHandY.toFixed(3)}, ${latest.rightHandZ.toFixed(3)} m` : 'N/A'
          }
        />
        <StatRow
          label="IK Tracking Error"
          value={
            latest?.ikTargetErrorMeters !== null && latest?.ikTargetErrorMeters !== undefined
              ? `${(latest.ikTargetErrorMeters * 100).toFixed(2)} cm`
              : 'N/A'
          }
        />
        <StatRow
          label="Center of Mass (X, Y, Z)"
          value={
            latest ? `${latest.comX.toFixed(3)}, ${latest.comY.toFixed(3)}, ${latest.comZ.toFixed(3)} m` : 'N/A'
          }
        />
        <StatRow label="Battery SOC / Pack Temp" value="N/A (No physical BMS)" />
        <StatRow label="Motor Winding Temp" value="N/A (No thermal sensor)" />
        <p className="mt-1.5 text-[9px] text-[#929BA5]">
          PD torque is computed from active controller gains (τ = clamp(Kp·Δq − Kd·q̇, ±Kp)). Unavailable physical hardware sensors report N/A.
        </p>
      </div>

      {/* Joint Position & Velocity Chart */}
      <div className="rounded border border-[#292F36] bg-[#171B20] p-2.5">
        <SectionHeader title={`Joint Angle & Velocity (${selectedJoint?.label ?? selectedJointId})`} />
        <div className="h-36 w-full">
          <ResponsiveContainer width="100%" height="100%">
            <LineChart data={chartSamples}>
              <CartesianGrid stroke="#292F36" strokeDasharray="3 3" />
              <XAxis dataKey="t" tick={{ fill: '#929BA5', fontSize: 9 }} />
              <YAxis tick={{ fill: '#929BA5', fontSize: 9 }} />
              <Tooltip
                contentStyle={{ backgroundColor: '#111418', borderColor: '#292F36', fontSize: '11px' }}
              />
              <Line type="monotone" dataKey="angle" name="Angle (°)" stroke="#76E34D" dot={false} strokeWidth={1.8} isAnimationActive={false} />
              <Line type="monotone" dataKey="vel" name="Vel (°/s)" stroke="#F5B942" dot={false} strokeWidth={1.4} isAnimationActive={false} />
            </LineChart>
          </ResponsiveContainer>
        </div>
      </div>

      {/* COM & End-Effector Height Chart */}
      <div className="rounded border border-[#292F36] bg-[#171B20] p-2.5">
        <SectionHeader title="COM Y vs Right Hand Height (m)" />
        <div className="h-36 w-full">
          <ResponsiveContainer width="100%" height="100%">
            <LineChart data={chartSamples}>
              <CartesianGrid stroke="#292F36" strokeDasharray="3 3" />
              <XAxis dataKey="t" tick={{ fill: '#929BA5', fontSize: 9 }} />
              <YAxis tick={{ fill: '#929BA5', fontSize: 9 }} domain={[0, 2]} />
              <Tooltip
                contentStyle={{ backgroundColor: '#111418', borderColor: '#292F36', fontSize: '11px' }}
              />
              <Line type="monotone" dataKey="comY" name="COM Y (m)" stroke="#F5B942" dot={false} strokeWidth={1.6} isAnimationActive={false} />
              <Line type="monotone" dataKey="handY" name="R Hand Y (m)" stroke="#38BDF8" dot={false} strokeWidth={1.6} isAnimationActive={false} />
            </LineChart>
          </ResponsiveContainer>
        </div>
      </div>
    </div>
  );
}
