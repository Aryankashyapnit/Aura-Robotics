import { useMemo, useState } from 'react';
import { Layers, RotateCcw, Search } from 'lucide-react';
import { COMPONENT_MAP, COMPONENT_SPECS } from '@/robotics/model/robotSpec';
import { useRobotStore } from '@/stores/useRobotStore';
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

  const [query, setQuery] = useState('');
  const [categoryFilter, setCategoryFilter] = useState<'All' | ComponentCategory>('All');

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
