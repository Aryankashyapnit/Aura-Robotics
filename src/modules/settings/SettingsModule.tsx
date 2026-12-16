import { useState } from 'react';
import { Download, FolderPlus, Link2, Save, Trash2, Unlink, Upload } from 'lucide-react';
import { useProjectStore } from '@/stores/useProjectStore';
import { useUiStore } from '@/stores/useUiStore';
import { useSimulationStore } from '@/stores/useSimulationStore';
import { useTelemetryStore } from '@/stores/useTelemetryStore';
import { backendBridge } from '@/services/backendBridge';
import { triggerTextDownload } from '@/services/telemetryExport';
import { ActionButton, CompactSlider, SectionHeader, StatRow } from '@/components/ui/EngineeringControls';
import type { QualityPreset } from '@/types/robotics';

export function SettingsModule() {
  const projects = useProjectStore((s) => s.projects);
  const activeProjectId = useProjectStore((s) => s.activeProjectId);
  const saveCurrentProject = useProjectStore((s) => s.saveCurrentProject);
  const createNewProject = useProjectStore((s) => s.createNewProject);
  const loadProject = useProjectStore((s) => s.loadProject);
  const deleteProject = useProjectStore((s) => s.deleteProject);
  const collectSnapshot = useProjectStore((s) => s.collectSnapshot);
  const importProjectFromJson = useProjectStore((s) => s.importProjectFromJson);

  const qualityPreset = useUiStore((s) => s.qualityPreset);
  const dpr = useUiStore((s) => s.dpr);
  const reducedMotion = useUiStore((s) => s.reducedMotion);
  const webglSupported = useUiStore((s) => s.webglSupported);
  const webgpuAvailable = useUiStore((s) => s.webgpuAvailable);
  const gpuInfo = useUiStore((s) => s.gpuInfo);
  const setQualityPreset = useUiStore((s) => s.setQualityPreset);
  const setDpr = useUiStore((s) => s.setDpr);
  const setReducedMotion = useUiStore((s) => s.setReducedMotion);

  const backendStatus = useSimulationStore((s) => s.backendStatus);
  const backendDetail = useSimulationStore((s) => s.backendDetail);

  const [newProjName, setNewProjName] = useState('');
  const [confirmDeleteId, setConfirmDeleteId] = useState<string | null>(null);
  const [importError, setImportError] = useState<string | null>(null);
  const [wsUrl, setWsUrl] = useState('ws://localhost:8765/ws/sim');

  const handleExportProject = () => {
    const snap = collectSnapshot();
    triggerTextDownload(
      `${snap.name.toLowerCase().replace(/[^a-z0-9]+/g, '-')}.aura-project.json`,
      JSON.stringify(snap, null, 2),
      'application/json',
    );
    useTelemetryStore.getState().logEvent('success', 'PROJECT', `Exported "${snap.name}" JSON.`);
  };

  const handleImportFile = (file: File | undefined) => {
    if (!file) return;
    setImportError(null);
    const reader = new FileReader();
    reader.onload = async () => {
      const res = await importProjectFromJson(String(reader.result));
      if (!res.ok) {
        setImportError(res.error ?? 'Failed to import project.');
      }
    };
    reader.readAsText(file);
  };

  return (
    <div className="space-y-3">
      {/* Local Project Persistence */}
      <div className="rounded border border-[#292F36] bg-[#171B20] p-2.5 space-y-2">
        <SectionHeader title="Local Projects (IndexedDB)" />

        <form
          onSubmit={async (e) => {
            e.preventDefault();
            await createNewProject(newProjName);
            setNewProjName('');
          }}
          className="flex gap-1"
        >
          <input
            type="text"
            value={newProjName}
            onChange={(e) => setNewProjName(e.target.value)}
            placeholder="New project name..."
            className="flex-1 min-w-0 rounded border border-[#292F36] bg-[#090B0D] px-2 py-1 text-[11px] text-[#F2F4F5]"
          />
          <ActionButton type="submit" variant="primary">
            <FolderPlus className="h-3 w-3" /> New
          </ActionButton>
        </form>

        <div className="flex gap-1.5">
          <ActionButton className="flex-1" onClick={saveCurrentProject}>
            <Save className="h-3 w-3" /> Save Active
          </ActionButton>
          <ActionButton onClick={handleExportProject} data-testid="project-export-btn">
            <Download className="h-3 w-3" /> Export
          </ActionButton>
          <label className="inline-flex cursor-pointer items-center gap-1 rounded border border-[#292F36] bg-[#171B20] px-2 py-1 text-[11px] hover:bg-[#20262D]">
            <Upload className="h-3 w-3" />
            <span>Import</span>
            <input
              type="file"
              accept="application/json"
              data-testid="project-import-input"
              className="hidden"
              onChange={(e) => handleImportFile(e.target.files?.[0])}
            />
          </label>
        </div>

        {importError && (
          <div className="rounded border border-[#EF5350]/60 bg-[#EF5350]/10 p-1.5 text-[10px] text-[#EF5350]">
            {importError}
          </div>
        )}

        <div className="max-h-40 overflow-y-auto space-y-1">
          {projects.map((p) => {
            const active = p.id === activeProjectId;
            return (
              <div
                key={p.id}
                className={`rounded border px-2 py-1.5 text-[11px] ${
                  active
                    ? 'border-[#76E34D] bg-[#76E34D]/10'
                    : 'border-[#292F36]/70 bg-[#111418]'
                }`}
              >
                <div className="flex items-center justify-between gap-2">
                  <button
                    type="button"
                    onClick={() => loadProject(p.id)}
                    className="truncate text-left font-medium text-[#F2F4F5] hover:text-[#76E34D]"
                  >
                    {p.name}
                  </button>
                  {confirmDeleteId === p.id ? (
                    <div className="flex items-center gap-1 shrink-0">
                      <button
                        type="button"
                        onClick={async () => {
                          await deleteProject(p.id);
                          setConfirmDeleteId(null);
                        }}
                        className="rounded bg-[#EF5350] px-1.5 py-0.5 text-[10px] text-white"
                      >
                        Confirm
                      </button>
                      <button
                        type="button"
                        onClick={() => setConfirmDeleteId(null)}
                        className="text-[10px] text-[#929BA5]"
                      >
                        Cancel
                      </button>
                    </div>
                  ) : (
                    <button
                      type="button"
                      onClick={() => setConfirmDeleteId(p.id)}
                      className="text-[#929BA5] hover:text-[#EF5350]"
                      title="Delete project"
                    >
                      <Trash2 className="h-3 w-3" />
                    </button>
                  )}
                </div>
              </div>
            );
          })}
        </div>
      </div>

      {/* Graphics & Performance */}
      <div className="rounded border border-[#292F36] bg-[#171B20] p-2.5 space-y-2">
        <SectionHeader title="Rendering Quality & Accessibility" />
        <div className="grid grid-cols-2 gap-1">
          {(
            [
              ['low', 'Performance'],
              ['medium', 'Balanced'],
              ['high', 'High Quality'],
              ['ultra', 'Cinematic'],
            ] as [QualityPreset, string][]
          ).map(([q, label]) => (
            <button
              key={q}
              type="button"
              onClick={() => setQualityPreset(q)}
              className={`rounded border px-1.5 py-1 text-[11px] ${
                qualityPreset === q
                  ? 'border-[#76E34D] bg-[#76E34D]/15 text-[#76E34D] font-medium'
                  : 'border-[#292F36] bg-[#111418] text-[#929BA5]'
              }`}
            >
              {label}
            </button>
          ))}
        </div>

        <CompactSlider
          label="Pixel Ratio (DPR)"
          value={dpr}
          min={0.5}
          max={2.0}
          step={0.1}
          onChange={(v) => setDpr(v)}
        />

        <label className="flex items-center gap-2 text-[11px] text-[#929BA5] cursor-pointer">
          <input
            type="checkbox"
            checked={reducedMotion}
            onChange={(e) => setReducedMotion(e.target.checked)}
            className="accent-[#76E34D]"
          />
          Reduced UI Motion Preference
        </label>

        <StatRow label="WebGL 2 Status" value={webglSupported ? 'AVAILABLE' : 'UNAVAILABLE'} accent={webglSupported ? 'green' : 'red'} />
        <StatRow
          label="WebGPU API Probe"
          value={webgpuAvailable ? 'DETECTED (WebGL2 Active)' : 'UNAVAILABLE (WebGL2 Active)'}
        />
        <StatRow
          label="Detected GPU"
          value={gpuInfo ? `${gpuInfo.hardwareTier.toUpperCase()} (${gpuInfo.maxTextureSize}px)` : 'Probing...'}
        />
        {gpuInfo && (
          <div className="rounded bg-[#090B0D] px-2 py-1 font-mono text-[10px] text-[#929BA5] truncate" title={gpuInfo.renderer}>
            {gpuInfo.renderer} · Recommended: {gpuInfo.recommendedPreset.toUpperCase()}
          </div>
        )}
      </div>

      {/* Optional Python / MuJoCo Bridge */}
      <div className="rounded border border-[#292F36] bg-[#171B20] p-2.5 space-y-2">
        <SectionHeader title="Optional MuJoCo WebSocket Bridge" />
        <input
          type="text"
          value={wsUrl}
          onChange={(e) => setWsUrl(e.target.value)}
          aria-label="Backend WebSocket URL"
          className="w-full rounded border border-[#292F36] bg-[#090B0D] px-2 py-1 font-mono text-[11px] text-[#F2F4F5]"
        />
        <div className="flex gap-1.5">
          {backendStatus === 'connected' ? (
            <ActionButton
              variant="danger"
              className="flex-1"
              onClick={() => backendBridge.disconnect()}
            >
              <Unlink className="h-3 w-3" /> Disconnect
            </ActionButton>
          ) : (
            <ActionButton
              className="flex-1"
              onClick={() => backendBridge.connect(wsUrl)}
            >
              <Link2 className="h-3 w-3" /> Connect Optional Backend
            </ActionButton>
          )}
        </div>
        <StatRow
          label="Bridge Status"
          value={backendStatus.toUpperCase()}
          accent={backendStatus === 'connected' ? 'green' : 'default'}
        />
        <p className="text-[10px] text-[#929BA5]">{backendDetail}</p>
      </div>
    </div>
  );
}
