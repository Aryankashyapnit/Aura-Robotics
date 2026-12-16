import { ChevronLeft, ChevronRight, Cpu } from 'lucide-react';
import { useUiStore } from '@/stores/useUiStore';
import { WORKSTATION_MODULES } from '@/app/moduleRegistry';

export function LeftSidebar() {
  const activeModule = useUiStore((s) => s.activeModule);
  const setActiveModule = useUiStore((s) => s.setActiveModule);
  const collapsed = useUiStore((s) => s.leftSidebarCollapsed);
  const togglePanel = useUiStore((s) => s.togglePanel);

  return (
    <aside
      aria-label="Workstation modules"
      className={`hidden lg:flex shrink-0 flex-col border-r border-[#292F36] bg-[#111418] transition-[width] duration-150 ${
        collapsed ? 'w-12' : 'w-44'
      }`}
    >
      <div className="flex items-center justify-between border-b border-[#292F36] px-2.5 py-2">
        {!collapsed && (
          <div className="flex items-center gap-1.5 font-mono text-[10px] tracking-[0.08em] text-[#929BA5]">
            <Cpu className="h-3 w-3 text-[#76E34D]" />
            <span>MODULES</span>
          </div>
        )}
        <button
          type="button"
          onClick={() => togglePanel('leftSidebarCollapsed')}
          className="rounded p-1 text-[#929BA5] hover:bg-[#171B20] hover:text-[#F2F4F5]"
          title={collapsed ? 'Expand sidebar' : 'Collapse sidebar'}
          aria-label={collapsed ? 'Expand sidebar' : 'Collapse sidebar'}
        >
          {collapsed ? <ChevronRight className="h-3.5 w-3.5" /> : <ChevronLeft className="h-3.5 w-3.5" />}
        </button>
      </div>

      <nav className="flex-1 overflow-y-auto p-1.5 space-y-0.5">
        {WORKSTATION_MODULES.map((mod) => {
          const Icon = mod.icon;
          const active = activeModule === mod.id;
          return (
            <button
              key={mod.id}
              type="button"
              data-testid={`nav-${mod.id}`}
              onClick={() => setActiveModule(mod.id)}
              title={mod.label}
              aria-current={active ? 'page' : undefined}
              className={`flex w-full items-center gap-2.5 rounded px-2 py-1.5 text-left text-xs transition-colors ${
                active
                  ? 'bg-[#171B20] text-[#76E34D] border border-[#292F36] font-medium'
                  : 'text-[#929BA5] hover:bg-[#171B20]/60 hover:text-[#F2F4F5] border border-transparent'
              }`}
            >
              <Icon className="h-3.5 w-3.5 shrink-0" />
              {!collapsed && <span className="truncate">{mod.label}</span>}
            </button>
          );
        })}
      </nav>

      {!collapsed && (
        <div className="border-t border-[#292F36] p-2 text-[10px] text-[#929BA5]">
          <div className="font-mono text-[#F2F4F5]">AURA MK-02</div>
          <div>1.75m · 65kg (Conceptual)</div>
          <div className="text-[#76E34D] font-mono">35 DOF Active</div>
        </div>
      )}
    </aside>
  );
}
