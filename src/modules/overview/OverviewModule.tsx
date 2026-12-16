import { ArrowRight, Bot, Box, Brain, Camera, Cpu, Film, FlaskConical, Layers, Play } from 'lucide-react';
import { AURA_MK01_METADATA, COMPONENT_SPECS, TOTAL_CONCEPTUAL_MASS_KG } from '@/robotics/model/robotSpec';
import { JOINT_DEFINITIONS } from '@/robotics/joints/jointConfig';
import { useUiStore } from '@/stores/useUiStore';
import { useSimulationStore } from '@/stores/useSimulationStore';
import { useTelemetryStore } from '@/stores/useTelemetryStore';
import { ActionButton, SectionHeader, StatRow } from '@/components/ui/EngineeringControls';
import type { ModuleId } from '@/types/robotics';

const QUICK_LAUNCH: { id: ModuleId; title: string; desc: string; icon: typeof Bot }[] = [
  { id: 'studio', title: 'Robot Studio', desc: '35-DOF pose control, materials & environments', icon: Bot },
  { id: 'anatomy', title: 'Anatomy Lab', desc: `0–100% exploded view & ${COMPONENT_SPECS.length} CAD assemblies`, icon: Layers },
  { id: 'motion', title: 'Motion Lab', desc: 'FK/IK arm target solver & keyframe timeline', icon: Play },
  { id: 'physics', title: 'Physics Lab', desc: 'Rapier dynamic bodies, spawner & COM stability', icon: Box },
  { id: 'vision', title: 'Vision Lab', desc: 'Head RGB/depth viewport & ground-truth labels', icon: Camera },
  { id: 'mission-control', title: 'AI Mission Control', desc: 'Validated natural-language command pipeline', icon: Brain },
  { id: 'training', title: 'Training Lab', desc: 'Repeated reach trials & parameter grid search', icon: FlaskConical },
];

export function OverviewModule() {
  const setActiveModule = useUiStore((s) => s.setActiveModule);
  const setShowcaseActive = useUiStore((s) => s.setShowcaseActive);
  const simulationMode = useSimulationStore((s) => s.simulationMode);
  const latest = useTelemetryStore((s) => s.latest);

  return (
    <div className="space-y-3">
      <div className="rounded border border-[#292F36] bg-[#171B20] p-3">
        <div className="flex items-center justify-between">
          <div>
            <div className="font-mono text-[10px] tracking-[0.08em] text-[#76E34D] uppercase">
              Active Platform
            </div>
            <h1 className="text-sm font-bold text-[#F2F4F5]">{AURA_MK01_METADATA.name}</h1>
            <p className="text-[11px] text-[#929BA5]">{AURA_MK01_METADATA.fullName}</p>
          </div>
          <Cpu className="h-6 w-6 text-[#76E34D]" />
        </div>
        <p className="mt-2 border-t border-[#292F36] pt-2 text-[11px] text-[#929BA5]">
          {AURA_MK01_METADATA.tagline}
        </p>
      </div>

      <div className="rounded border border-[#292F36] bg-[#171B20] p-2.5">
        <SectionHeader title="Conceptual Specifications" />
        <StatRow label="Target Height" value={`${AURA_MK01_METADATA.targetHeightMeters.toFixed(2)} m`} />
        <StatRow label="Nominal Mass" value={`${TOTAL_CONCEPTUAL_MASS_KG.toFixed(1)} kg`} />
        <StatRow label="Body / Hand DOF" value={`${AURA_MK01_METADATA.bodyDofCount} + ${AURA_MK01_METADATA.handDofCount} (${JOINT_DEFINITIONS.length})`} />
        <StatRow label="CAD Sub-Assemblies" value={`${COMPONENT_SPECS.length} named parts`} />
        <StatRow label="Simulation Mode" value={simulationMode.toUpperCase()} accent="green" />
        <StatRow
          label="Measured Viewport"
          value={latest ? `${latest.fps.toFixed(1)} FPS` : 'Initializing...'}
        />
        <p className="mt-2 rounded bg-[#090B0D] p-2 text-[10px] leading-relaxed text-[#929BA5]">
          {AURA_MK01_METADATA.disclaimer}
        </p>
      </div>

      <div className="rounded border border-[#292F36] bg-[#171B20] p-2.5 space-y-1.5">
        <SectionHeader title="Engineering Workbenches" />
        {QUICK_LAUNCH.map((item) => {
          const Icon = item.icon;
          return (
            <button
              key={item.id}
              type="button"
              onClick={() => setActiveModule(item.id)}
              className="flex w-full items-center justify-between rounded border border-[#292F36]/70 bg-[#111418] px-2.5 py-2 text-left hover:border-[#76E34D]/60"
            >
              <div className="flex items-center gap-2.5 min-w-0">
                <Icon className="h-4 w-4 shrink-0 text-[#76E34D]" />
                <div className="min-w-0">
                  <div className="text-xs font-medium text-[#F2F4F5]">{item.title}</div>
                  <div className="truncate text-[10px] text-[#929BA5]">{item.desc}</div>
                </div>
              </div>
              <ArrowRight className="h-3.5 w-3.5 shrink-0 text-[#929BA5]" />
            </button>
          );
        })}
      </div>

      <div className="flex gap-1.5">
        <ActionButton
          variant="primary"
          className="flex-1"
          onClick={() => setActiveModule('studio')}
        >
          Open Robot Studio
        </ActionButton>
        <ActionButton
          onClick={() => setShowcaseActive(true)}
          title="Launch Cinematic Showcase"
        >
          <Film className="h-3.5 w-3.5 text-[#76E34D]" /> Showcase
        </ActionButton>
        <ActionButton
          className="flex-1"
          onClick={() => setActiveModule('mission-control')}
        >
          Command Robot
        </ActionButton>
      </div>
    </div>
  );
}
