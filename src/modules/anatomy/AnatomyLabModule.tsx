import { useMemo, useState } from 'react';
import { Download, Layers, RotateCcw, Search, Wrench } from 'lucide-react';
import { AURA_MK02_METADATA, COMPONENT_MAP, COMPONENT_SPECS, LINK_MASS_SPECS } from '@/robotics/model/robotSpec';
import { useRobotStore } from '@/stores/useRobotStore';
import { useUiStore } from '@/stores/useUiStore';
import { ActionButton, CompactSlider, SectionHeader, StatRow } from '@/components/ui/EngineeringControls';
import type { ComponentCategory } from '@/types/robotics';

const CATEGORIES: ('All' | ComponentCategory)[] = [
  'All',
  'Structural Frame',
  'Actuators',
  'Body Panels',
  'Sensors',
  'Power System',
  'Computing Module',
  'Mechanical Joints',
];

export function AnatomyLabModule() {
  const explodedFactor = useRobotStore((s) => s.explodedFactor);
  const setExplodedFactor = useRobotStore((s) => s.setExplodedFactor);
  const selectedComponentId = useRobotStore((s) => s.selectedComponentId);
  const selectComponent = useRobotStore((s) => s.selectComponent);
  const showAxes = useUiStore((s) => s.showAxes);
  const showColliders = useUiStore((s) => s.showColliders);
  const showStability = useUiStore((s) => s.showStability);
  const showLabels = useUiStore((s) => s.showLabels);
  const toggleFlag = useUiStore((s) => s.toggleFlag);

  const [query, setQuery] = useState('');
  const [categoryFilter, setCategoryFilter] = useState<'All' | ComponentCategory>('All');
  const [engMode, setEngMode] = useState(true);

  const totalLinkMass = useMemo(
    () => LINK_MASS_SPECS.reduce((acc, l) => acc + l.conceptualMassKg, 0),
    [],
  );

  const filteredComponents = useMemo(() => {
    const q = query.trim().toLowerCase();
    return COMPONENT_SPECS.filter((c) => {
      const catOk = categoryFilter === 'All' || c.category === categoryFilter;
      const qOk =
        !q ||
        c.label.toLowerCase().includes(q) ||
        c.id.toLowerCase().includes(q) ||
        c.linkId.toLowerCase().includes(q) ||
        c.category.toLowerCase().includes(q);
      return catOk && qOk;
    });
  }, [query, categoryFilter]);

  const groupedByLink = useMemo(() => {
    const map = new Map<string, typeof COMPONENT_SPECS>();
    for (const c of filteredComponents) {
      const arr = map.get(c.linkId) ?? [];
      arr.push(c);
      map.set(c.linkId, arr);
    }
    return Array.from(map.entries());
  }, [filteredComponents]);

  const selected = selectedComponentId ? COMPONENT_MAP[selectedComponentId] : null;

  return (
    <div className="space-y-3">
      {/* Exploded View Control */}
      <div className="rounded border border-[#292F36] bg-[#171B20] p-2.5 space-y-2.5">
        <SectionHeader
          title="Exploded Mechanical View"
          right={<Layers className="h-3.5 w-3.5 text-[#76E34D]" />}
        />

        <CompactSlider
          label="Assembly Explosion"
          value={Math.round(explodedFactor * 100)}
          min={0}
          max={100}
          step={1}
          unit="%"
          precision={0}
          testId="anatomy-explode-slider"
          onChange={(pct) => setExplodedFactor(pct / 100)}
        />

        <div className="grid grid-cols-3 gap-1.5">
          <ActionButton
            onClick={() => setExplodedFactor(0)}
            variant={explodedFactor === 0 ? 'primary' : 'secondary'}
            data-testid="anatomy-assemble-btn"
          >
            <RotateCcw className="h-3 w-3" /> 0% Assemble
          </ActionButton>
          <ActionButton onClick={() => setExplodedFactor(0.45)}>45% Inspect</ActionButton>
          <ActionButton onClick={() => setExplodedFactor(1.0)}>100% Explode</ActionButton>
        </div>
      </div>

      {/* MK-09 Compact Mechanical Engineering Workspace */}
      <div className="rounded border border-[#292F36] bg-[#171B20] p-2.5 space-y-2">
        <SectionHeader
          title="Mechanical Engineering Mode"
          right={
            <button
              type="button"
              onClick={() => setEngMode((v) => !v)}
              className="flex items-center gap-1 font-mono text-[10px] text-[#76E34D] hover:underline"
            >
              <Wrench className="h-3 w-3" /> {engMode ? 'Hide' : 'Show'}
            </button>
          }
        />
        {engMode && (
          <div className="space-y-2">
            <div className="grid grid-cols-2 gap-1">
              <ActionButton onClick={() => toggleFlag('showAxes')} variant={showAxes ? 'primary' : 'secondary'}>
                Joint Axes {showAxes ? 'ON' : 'OFF'}
              </ActionButton>
              <ActionButton onClick={() => toggleFlag('showColliders')} variant={showColliders ? 'primary' : 'secondary'}>
                Colliders {showColliders ? 'ON' : 'OFF'}
              </ActionButton>
              <ActionButton onClick={() => toggleFlag('showStability')} variant={showStability ? 'primary' : 'secondary'}>
                COM & Forces {showStability ? 'ON' : 'OFF'}
              </ActionButton>
              <ActionButton onClick={() => toggleFlag('showLabels')} variant={showLabels ? 'primary' : 'secondary'}>
                Part Labels {showLabels ? 'ON' : 'OFF'}
              </ActionButton>
            </div>
            <StatRow label="Height / DOFs" value={`${AURA_MK02_METADATA.targetHeightMeters.toFixed(2)} m / ${AURA_MK02_METADATA.totalDofCount}`} />
            <StatRow label="Hand Open Clearance" value="0.1575 m (MK-09)" />
            <StatRow label="Total Link Mass" value={`${totalLinkMass.toFixed(2)} kg`} />
            <div className="max-h-24 overflow-y-auto rounded border border-[#292F36] bg-[#111418] p-1.5 space-y-0.5">
              {LINK_MASS_SPECS.map((lm) => (
                <div key={lm.linkId} className="flex justify-between font-mono text-[10px] text-[#929BA5]">
                  <span className="truncate">{lm.linkId}</span>
                  <span className="text-[#F2F4F5]">{lm.conceptualMassKg.toFixed(2)} kg</span>
                </div>
              ))}
            </div>
            <div className="grid grid-cols-2 gap-1.5">
              <a
                href="/models/aura-hand-assembly.stl"
                download="aura-hand-assembly.stl"
                className="flex items-center justify-center gap-1 rounded border border-[#292F36] bg-[#111418] px-2 py-1 font-mono text-[10px] text-[#F2F4F5] hover:border-[#76E34D]"
              >
                <Download className="h-3 w-3 text-[#76E34D]" /> Hand STL
              </a>
              <a
                href="/models/aura-mk02.glb"
                download="aura-mk02.glb"
                className="flex items-center justify-center gap-1 rounded border border-[#292F36] bg-[#111418] px-2 py-1 font-mono text-[10px] text-[#F2F4F5] hover:border-[#76E34D]"
              >
                <Download className="h-3 w-3 text-[#76E34D]" /> Robot GLB
              </a>
            </div>
          </div>
        )}
      </div>

      {/* Selected Part Connections & Specs */}
      {selected && (
        <div className="rounded border border-[#292F36] bg-[#171B20] p-2.5 space-y-1.5">
          <SectionHeader title="Assembly Inspection" />
          <div className="text-xs font-semibold text-[#F2F4F5]">{selected.label}</div>
          <div className="font-mono text-[10px] text-[#76E34D]">{selected.category}</div>
          <p className="text-[11px] text-[#929BA5]">{selected.description}</p>
          <StatRow label="Link Node" value={selected.linkId} />
          <StatRow label="Est. Mass" value={`${selected.conceptualMassKg.toFixed(2)} kg`} />
          <StatRow label="Material" value={selected.materialRole} />
          <div className="pt-1">
            <div className="font-mono text-[10px] text-[#929BA5] mb-1">CONNECTED SUB-ASSEMBLIES</div>
            <div className="flex flex-wrap gap-1">
              {selected.connections.map((cid) => (
                <button
                  key={cid}
                  type="button"
                  onClick={() => selectComponent(cid)}
                  className="rounded border border-[#292F36] bg-[#111418] px-1.5 py-0.5 font-mono text-[10px] text-[#F2F4F5] hover:border-[#76E34D]"
                >
                  {COMPONENT_MAP[cid]?.label ?? cid}
                </button>
              ))}
            </div>
          </div>
        </div>
      )}

      {/* Searchable Component Tree */}
      <div className="rounded border border-[#292F36] bg-[#171B20] p-2.5 space-y-2">
        <SectionHeader
          title={`Component Tree (${filteredComponents.length}/${COMPONENT_SPECS.length})`}
        />

        <div className="relative">
          <Search className="pointer-events-none absolute left-2 top-1/2 h-3.5 w-3.5 -translate-y-1/2 text-[#929BA5]" />
          <input
            type="text"
            value={query}
            onChange={(e) => setQuery(e.target.value)}
            placeholder="Search actuator, sensor, frame..."
            aria-label="Search robot components"
            className="w-full rounded border border-[#292F36] bg-[#090B0D] pl-7 pr-2 py-1 text-xs text-[#F2F4F5]"
          />
        </div>

        <div className="flex flex-wrap gap-1">
          {CATEGORIES.map((cat) => (
            <button
              key={cat}
              type="button"
              onClick={() => setCategoryFilter(cat)}
              className={`rounded px-1.5 py-0.5 text-[10px] ${
                categoryFilter === cat
                  ? 'bg-[#76E34D] text-[#090B0D] font-semibold'
                  : 'bg-[#111418] text-[#929BA5] hover:text-[#F2F4F5]'
              }`}
            >
              {cat}
            </button>
          ))}
        </div>

        <div className="max-h-72 overflow-y-auto space-y-2 pr-1">
          {groupedByLink.map(([linkId, items]) => (
            <div key={linkId} className="space-y-0.5">
              <div className="font-mono text-[10px] uppercase text-[#929BA5] px-1">{linkId}</div>
              {items.map((item) => {
                const active = selectedComponentId === item.id;
                return (
                  <button
                    key={item.id}
                    type="button"
                    onClick={() => selectComponent(item.id)}
                    className={`flex w-full items-center justify-between rounded px-2 py-1 text-left text-[11px] ${
                      active
                        ? 'border border-[#76E34D] bg-[#76E34D]/10 text-[#F2F4F5]'
                        : 'border border-transparent bg-[#111418] text-[#929BA5] hover:text-[#F2F4F5]'
                    }`}
                  >
                    <span className="truncate">{item.label}</span>
                    <span className="ml-1 shrink-0 font-mono text-[9px] text-[#929BA5]">
                      {item.conceptualMassKg.toFixed(1)}kg
                    </span>
                  </button>
                );
              })}
            </div>
          ))}
        </div>
      </div>
    </div>
  );
}
