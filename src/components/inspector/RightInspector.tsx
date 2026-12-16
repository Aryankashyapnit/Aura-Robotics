import { useCallback, useEffect, useState } from 'react';
import { ChevronLeft, ChevronRight, RotateCcw, Sliders } from 'lucide-react';
import {
  JOINT_DEFINITIONS,
  JOINT_MAP,
  RAD_TO_DEG,
  DEG_TO_RAD,
  estimateJointPdTorqueNm,
} from '@/robotics/joints/jointConfig';
import { COMPONENT_MAP, LINK_MASS_SPECS } from '@/robotics/model/robotSpec';
import { liveFrameState } from '@/robotics/model/liveFrameState';
import { useRobotStore } from '@/stores/useRobotStore';
import { useSimulationStore } from '@/stores/useSimulationStore';
import { useUiStore } from '@/stores/useUiStore';
import { ActionButton, CompactSlider, SectionHeader, StatRow } from '@/components/ui/EngineeringControls';
import type { JointCategory } from '@/types/robotics';

const JOINT_CATEGORIES: JointCategory[] = [
  'Head & Neck',
  'Spine & Waist',
  'Left Arm',
  'Right Arm',
  'Left Leg',
  'Right Leg',
  'Hands & Fingers',
];

export function RightInspector() {
  const collapsed = useUiStore((s) => s.rightInspectorCollapsed);
  const rightInspectorWidth = useUiStore((s) => s.rightInspectorWidth);
  const togglePanel = useUiStore((s) => s.togglePanel);
  const setPanelSize = useUiStore((s) => s.setPanelSize);
  const simulationMode = useSimulationStore((s) => s.simulationMode);
  const emergencyStopped = useSimulationStore((s) => s.emergencyStopped);
  const globalMotorScale = useSimulationStore((s) => s.physicsConfig.motorStrength);
  const globalDampingScale = useSimulationStore((s) => s.physicsConfig.jointDamping);

  const selectedComponentId = useRobotStore((s) => s.selectedComponentId);
  const selectedJointId = useRobotStore((s) => s.selectedJointId);
  const targetAngles = useRobotStore((s) => s.targetAngles);
  const motorStrengths = useRobotStore((s) => s.motorStrengths);
  const jointDampings = useRobotStore((s) => s.jointDampings);

  const selectJoint = useRobotStore((s) => s.selectJoint);
  const setJointAngle = useRobotStore((s) => s.setJointAngle);
  const setMotorStrength = useRobotStore((s) => s.setMotorStrength);
  const setJointDamping = useRobotStore((s) => s.setJointDamping);
  const resetToNeutral = useRobotStore((s) => s.resetToNeutral);
  const mirrorFromSide = useRobotStore((s) => s.mirrorFromSide);

  // Sample 10Hz measured values for inspector readout
  const [, setTick] = useState(0);
  useEffect(() => {
    const id = setInterval(() => setTick((t) => (t + 1) % 1000), 120);
    return () => clearInterval(id);
  }, []);

  const startResize = useCallback(
    (e: React.MouseEvent<HTMLDivElement>) => {
      if (collapsed) return;
      e.preventDefault();
      const startX = e.clientX;
      const startWidth = rightInspectorWidth;
      const onMove = (ev: MouseEvent) => {
        setPanelSize('rightInspectorWidth', startWidth + (startX - ev.clientX));
      };
      const onUp = () => {
        window.removeEventListener('mousemove', onMove);
        window.removeEventListener('mouseup', onUp);
      };
      window.addEventListener('mousemove', onMove);
      window.addEventListener('mouseup', onUp);
    },
    [collapsed, rightInspectorWidth, setPanelSize],
  );

  if (collapsed) {
    return (
      <aside className="hidden xl:flex shrink-0 flex-col items-center border-l border-[#292F36] bg-[#111418] py-2 w-10">
        <button
          type="button"
          onClick={() => togglePanel('rightInspectorCollapsed')}
          className="rounded p-1 text-[#929BA5] hover:bg-[#171B20] hover:text-[#F2F4F5]"
          title="Expand Right Inspector"
          aria-label="Expand Right Inspector"
        >
          <ChevronLeft className="h-4 w-4" />
        </button>
        <span className="mt-4 [writing-mode:vertical-rl] font-mono text-[10px] tracking-widest text-[#929BA5]">
          INSPECTOR
        </span>
      </aside>
    );
  }

  const component = selectedComponentId ? COMPONENT_MAP[selectedComponentId] : null;
  const joint = JOINT_MAP[selectedJointId] ?? JOINT_DEFINITIONS[0]!;
  const targetRad = targetAngles[joint.id] ?? joint.defaultAngle;
  const measuredRad = liveFrameState.measuredAngles[joint.id] ?? joint.defaultAngle;
  const velRad = liveFrameState.jointVelocities[joint.id] ?? 0;
  const targetDeg = targetRad * RAD_TO_DEG;
  const measuredDeg = measuredRad * RAD_TO_DEG;
  const measuredVelDeg = velRad * RAD_TO_DEG;
  const minDeg = joint.minAngle * RAD_TO_DEG;
  const maxDeg = joint.maxAngle * RAD_TO_DEG;
  const strength = motorStrengths[joint.id] ?? joint.defaultMotorStrength;
  const damping = jointDampings[joint.id] ?? joint.defaultDamping;
  const effectiveKp = strength * (simulationMode === 'dynamic' ? globalMotorScale : 1);
  const effectiveKd = damping * (simulationMode === 'dynamic' ? globalDampingScale : 1);
  const torqueEstimate = estimateJointPdTorqueNm(
    targetRad,
    measuredRad,
    velRad,
    effectiveKp,
    effectiveKd,
    emergencyStopped,
  );

  const linkSpec = component
    ? LINK_MASS_SPECS.find((l) => l.linkId === component.linkId)
    : LINK_MASS_SPECS[1];

  return (
    <aside
      aria-label="Engineering Inspector"
      style={{ width: rightInspectorWidth }}
      className="relative hidden xl:flex shrink-0 flex-col border-l border-[#292F36] bg-[#111418]"
    >
      <div
        role="separator"
        aria-orientation="vertical"
        aria-label="Resize engineering inspector"
        onMouseDown={startResize}
        className="absolute -left-1 inset-y-0 z-20 w-2 cursor-ew-resize hover:bg-[#76E34D]/35"
      />
      <div className="flex items-center justify-between border-b border-[#292F36] px-3 py-2">
        <div className="flex items-center gap-1.5 font-mono text-[10px] tracking-[0.08em] text-[#929BA5]">
          <Sliders className="h-3.5 w-3.5 text-[#76E34D]" />
          <span>INSPECTOR</span>
        </div>
        <button
          type="button"
          onClick={() => togglePanel('rightInspectorCollapsed')}
          className="rounded p-1 text-[#929BA5] hover:bg-[#171B20] hover:text-[#F2F4F5]"
          title="Collapse Inspector"
          aria-label="Collapse Inspector"
        >
          <ChevronRight className="h-3.5 w-3.5" />
        </button>
      </div>

      <div className="flex-1 overflow-y-auto p-3 space-y-4">
        {/* Selected Mechanical Component */}
        <section className="rounded border border-[#292F36] bg-[#171B20] p-2.5">
          <SectionHeader
            title="Selected Component"
            right={
              component && (
                <span className="rounded bg-[#090B0D] px-1.5 py-0.5 font-mono text-[9px] text-[#76E34D]">
                  {component.category}
                </span>
              )
            }
          />
          {component ? (
            <div className="space-y-1">
              <div className="text-xs font-semibold text-[#F2F4F5]">{component.label}</div>
              <div className="font-mono text-[10px] text-[#929BA5]">{component.id}</div>
              <p className="text-[11px] text-[#929BA5] pt-0.5">{component.description}</p>
              <div className="pt-1 border-t border-[#292F36]/70 mt-1.5">
                <StatRow label="Parent Link" value={component.linkId} />
                <StatRow label="Material Finish" value={component.materialRole} />
                <StatRow label="Est. Part Mass" value={`${component.conceptualMassKg.toFixed(2)} kg`} />
                {linkSpec && (
                  <StatRow label="Link Assembly Mass" value={`${linkSpec.conceptualMassKg.toFixed(2)} kg`} />
                )}
              </div>
              <div className="mt-1 rounded bg-[#090B0D] px-2 py-1 text-[10px] text-[#929BA5]">
                Conceptual engineering metadata; not physical BOM hardware data.
              </div>
            </div>
          ) : (
            <div className="text-[11px] text-[#929BA5]">
              Click any robot part in the 3D viewport to inspect its mechanical properties.
            </div>
          )}
        </section>

        {/* Active Joint Properties & Motor Config */}
        <section className="rounded border border-[#292F36] bg-[#171B20] p-2.5 space-y-2.5">
          <SectionHeader
            title="Joint Actuator"
            right={
              <span className="font-mono text-[10px] text-[#76E34D] uppercase">
                Axis {joint.axis}
              </span>
            }
          />

          <select
            aria-label="Select Joint"
            value={joint.id}
            onChange={(e) => selectJoint(e.target.value)}
            className="w-full rounded border border-[#292F36] bg-[#090B0D] px-2 py-1 text-xs text-[#F2F4F5]"
          >
            {JOINT_CATEGORIES.map((cat) => (
              <optgroup key={cat} label={cat}>
                {JOINT_DEFINITIONS.filter((j) => j.category === cat).map((j) => (
                  <option key={j.id} value={j.id}>
                    {j.label} ({j.id})
                  </option>
                ))}
              </optgroup>
            ))}
          </select>

          <CompactSlider
            label="Target Angle"
            value={targetDeg}
            min={Number(minDeg.toFixed(1))}
            max={Number(maxDeg.toFixed(1))}
            step={0.5}
            unit="deg"
            precision={1}
            testId="inspector-joint-slider"
            onChange={(degVal) => setJointAngle(joint.id, degVal * DEG_TO_RAD)}
          />

          <div className="border-t border-[#292F36]/70 pt-1.5 space-y-0.5">
            <StatRow label="Parent → Child" value={`${joint.parentLink} → ${joint.childLink}`} />
            <StatRow
              label="Limits"
              value={`${minDeg.toFixed(0)}° .. ${maxDeg.toFixed(0)}°`}
            />
            <StatRow label="Measured Angle" value={`${measuredDeg.toFixed(2)}°`} accent="green" />
            <StatRow label="Velocity" value={`${measuredVelDeg.toFixed(1)} °/s`} />
            <StatRow
              label="Est. PD Torque (Model)"
              value={`${torqueEstimate.toFixed(2)} N·m`}
              accent="amber"
            />
            <div className="text-[9px] text-[#929BA5] font-mono">
              τ = clamp(Kp·Δq − Kd·q̇, ±Kp) · (Kp={effectiveKp.toFixed(0)}, Kd={effectiveKd.toFixed(1)})
            </div>
            <StatRow label="Max Velocity" value={`${(joint.maxVelocity * RAD_TO_DEG).toFixed(0)} °/s`} />
          </div>

          <div className="border-t border-[#292F36]/70 pt-2 space-y-2">
            <CompactSlider
              label="Motor Stiffness"
              value={strength}
              min={5}
              max={300}
              step={1}
              unit="N·m"
              precision={0}
              onChange={(v) => setMotorStrength(joint.id, v)}
            />
            <CompactSlider
              label="Joint Damping"
              value={damping}
              min={0.2}
              max={30}
              step={0.2}
              unit="N·m·s"
              precision={1}
              onChange={(v) => setJointDamping(joint.id, v)}
            />
          </div>

          <div className="flex items-center gap-1.5 pt-1">
            <ActionButton onClick={() => setJointAngle(joint.id, joint.defaultAngle)} className="flex-1">
              <RotateCcw className="h-3 w-3" /> Default
            </ActionButton>
            <ActionButton onClick={() => mirrorFromSide('l')} className="flex-1" title="Mirror Left pose to Right">
              L → R
            </ActionButton>
            <ActionButton onClick={resetToNeutral} className="flex-1">
              Neutral
            </ActionButton>
          </div>
        </section>

        {/* Sensors & End-Effectors Live State */}
        <section className="rounded border border-[#292F36] bg-[#171B20] p-2.5">
          <SectionHeader title="Sensors & Kinematics" />
          <StatRow
            label="L Hand EE"
            value={liveFrameState.endEffectors.leftHand.map((v) => v.toFixed(2)).join(', ')}
          />
          <StatRow
            label="R Hand EE"
            value={liveFrameState.endEffectors.rightHand.map((v) => v.toFixed(2)).join(', ')}
          />
          <StatRow
            label="Head Camera"
            value={liveFrameState.endEffectors.headCamera.map((v) => v.toFixed(2)).join(', ')}
          />
          <StatRow label="Battery / Temp" value="N/A (Simulated)" />
        </section>
      </div>
    </aside>
  );
}
