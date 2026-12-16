import { useState } from 'react';
import { Camera, FlipHorizontal2, Plus, RotateCcw } from 'lucide-react';
import {
  DEG_TO_RAD,
  JOINT_DEFINITIONS,
  RAD_TO_DEG,
} from '@/robotics/joints/jointConfig';
import { useRobotStore } from '@/stores/useRobotStore';
import { useUiStore } from '@/stores/useUiStore';
import { useTelemetryStore } from '@/stores/useTelemetryStore';
import { ActionButton, CompactSlider, SectionHeader } from '@/components/ui/EngineeringControls';
import type { EnvironmentPreset, JointCategory, RenderMode } from '@/types/robotics';

const CATEGORIES: JointCategory[] = [
  'Head & Neck',
  'Spine & Waist',
  'Left Arm',
  'Right Arm',
  'Left Leg',
  'Right Leg',
  'Hands & Fingers',
];

const ENVIRONMENTS: { id: EnvironmentPreset; label: string }[] = [
  { id: 'dark_studio', label: 'Studio' },
  { id: 'white_lab', label: 'Robotics Lab' },
  { id: 'warehouse', label: 'Warehouse' },
];

const RENDER_MODES: { id: RenderMode; label: string }[] = [
  { id: 'solid', label: 'Solid' },
  { id: 'wireframe', label: 'Wireframe' },
  { id: 'xray', label: 'X-Ray' },
  { id: 'skeleton', label: 'Skeleton' },
];

export function RobotStudioModule() {
  const environment = useUiStore((s) => s.environment);
  const renderMode = useUiStore((s) => s.renderMode);
  const showGrid = useUiStore((s) => s.showGrid);
  const showGround = useUiStore((s) => s.showGround);
  const showAxes = useUiStore((s) => s.showAxes);
  const showLabels = useUiStore((s) => s.showLabels);
  const showColliders = useUiStore((s) => s.showColliders);
  const orthographic = useUiStore((s) => s.orthographic);
  const setEnvironment = useUiStore((s) => s.setEnvironment);
  const setRenderMode = useUiStore((s) => s.setRenderMode);
  const setOrthographic = useUiStore((s) => s.setOrthographic);
  const toggleFlag = useUiStore((s) => s.toggleFlag);
  const triggerCameraReset = useUiStore((s) => s.triggerCameraReset);
  const requestScreenshot = useUiStore((s) => s.requestScreenshot);

  const targetAngles = useRobotStore((s) => s.targetAngles);
  const savedPoses = useRobotStore((s) => s.savedPoses);
  const setJointAngle = useRobotStore((s) => s.setJointAngle);
  const selectJoint = useRobotStore((s) => s.selectJoint);
  const resetToNeutral = useRobotStore((s) => s.resetToNeutral);
  const resetToZero = useRobotStore((s) => s.resetToZero);
  const mirrorFromSide = useRobotStore((s) => s.mirrorFromSide);
  const saveCurrentPose = useRobotStore((s) => s.saveCurrentPose);
  const loadPosePreset = useRobotStore((s) => s.loadPosePreset);

  const [activeCat, setActiveCat] = useState<JointCategory>('Right Arm');
  const [poseName, setPoseName] = useState('');

  const categoryJoints = JOINT_DEFINITIONS.filter((j) => j.category === activeCat);

  return (
    <div className="space-y-3">
      {/* Environments & Rendering */}
      <div className="rounded border border-[#292F36] bg-[#171B20] p-2.5 space-y-2.5">
        <SectionHeader title="Studio Environment & Shading" />
        <div className="grid grid-cols-3 gap-1">
          {ENVIRONMENTS.map((env) => (
            <button
              key={env.id}
              type="button"
              onClick={() => setEnvironment(env.id)}
              className={`rounded border px-1.5 py-1 text-[11px] ${
                environment === env.id
                  ? 'border-[#76E34D] bg-[#76E34D]/15 text-[#76E34D] font-medium'
                  : 'border-[#292F36] bg-[#111418] text-[#929BA5] hover:text-[#F2F4F5]'
              }`}
            >
              {env.label}
            </button>
          ))}
        </div>

        <div className="grid grid-cols-4 gap-1">
          {RENDER_MODES.map((rm) => (
            <button
              key={rm.id}
              type="button"
              onClick={() => setRenderMode(rm.id)}
              className={`rounded border px-1.5 py-1 text-[11px] ${
                renderMode === rm.id
                  ? 'border-[#76E34D] bg-[#76E34D]/15 text-[#76E34D] font-medium'
                  : 'border-[#292F36] bg-[#111418] text-[#929BA5] hover:text-[#F2F4F5]'
              }`}
            >
              {rm.label}
            </button>
          ))}
        </div>

        <div className="grid grid-cols-2 gap-1.5 text-[11px]">
          <label className="flex items-center gap-1.5 rounded border border-[#292F36] bg-[#111418] px-2 py-1 cursor-pointer">
            <input
              type="checkbox"
              checked={showGround}
              onChange={() => toggleFlag('showGround')}
              className="accent-[#76E34D]"
            />
            <span>Ground Plane</span>
          </label>
          <label className="flex items-center gap-1.5 rounded border border-[#292F36] bg-[#111418] px-2 py-1 cursor-pointer">
            <input
              type="checkbox"
              checked={showGrid}
              onChange={() => toggleFlag('showGrid')}
              className="accent-[#76E34D]"
            />
            <span>Metric Grid</span>
          </label>
          <label className="flex items-center gap-1.5 rounded border border-[#292F36] bg-[#111418] px-2 py-1 cursor-pointer">
            <input
              type="checkbox"
              checked={showLabels}
              onChange={() => toggleFlag('showLabels')}
              className="accent-[#76E34D]"
            />
            <span>Part Labels</span>
          </label>
          <label className="flex items-center gap-1.5 rounded border border-[#292F36] bg-[#111418] px-2 py-1 cursor-pointer">
            <input
              type="checkbox"
              checked={showAxes}
              onChange={() => toggleFlag('showAxes')}
              className="accent-[#76E34D]"
            />
            <span>World Axes</span>
          </label>
          <label className="flex items-center gap-1.5 rounded border border-[#292F36] bg-[#111418] px-2 py-1 cursor-pointer">
            <input
              type="checkbox"
              checked={orthographic}
              onChange={(e) => setOrthographic(e.target.checked)}
              className="accent-[#76E34D]"
            />
            <span>Orthographic</span>
          </label>
          <label className="flex items-center gap-1.5 rounded border border-[#292F36] bg-[#111418] px-2 py-1 cursor-pointer">
            <input
              type="checkbox"
              checked={showColliders}
              onChange={() => toggleFlag('showColliders')}
              className="accent-[#76E34D]"
            />
            <span>Collision Proxies</span>
          </label>
        </div>

        <div className="flex gap-1.5">
          <ActionButton onClick={triggerCameraReset} className="flex-1">
            <RotateCcw className="h-3 w-3" /> Reset Cam
          </ActionButton>
          <ActionButton onClick={requestScreenshot} className="flex-1">
            <Camera className="h-3 w-3" /> Screenshot
          </ActionButton>
        </div>
      </div>

      {/* Pose Library */}
      <div className="rounded border border-[#292F36] bg-[#171B20] p-2.5 space-y-2">
        <SectionHeader title="Pose Presets & Mirroring" />
        <div className="grid grid-cols-2 gap-1">
          {savedPoses.map((preset) => (
            <button
              key={preset.id}
              type="button"
              onClick={() => {
                loadPosePreset(preset.id);
                useTelemetryStore.getState().logEvent('info', 'POSE', `Applied "${preset.name}".`);
              }}
              title={preset.description}
              className="truncate rounded border border-[#292F36] bg-[#111418] px-2 py-1 text-left text-[11px] text-[#F2F4F5] hover:border-[#76E34D]/60"
            >
              {preset.name}
            </button>
          ))}
        </div>

        <form
          onSubmit={(e) => {
            e.preventDefault();
            if (!poseName.trim()) return;
            saveCurrentPose(poseName);
            useTelemetryStore.getState().logEvent('success', 'POSE', `Saved pose "${poseName.trim()}".`);
            setPoseName('');
          }}
          className="flex gap-1"
        >
          <input
            type="text"
            value={poseName}
            onChange={(e) => setPoseName(e.target.value)}
            placeholder="Save current pose name..."
            className="flex-1 min-w-0 rounded border border-[#292F36] bg-[#090B0D] px-2 py-1 text-[11px] text-[#F2F4F5]"
          />
          <ActionButton type="submit" variant="primary">
            <Plus className="h-3 w-3" /> Save
          </ActionButton>
        </form>

        <div className="grid grid-cols-4 gap-1">
          <ActionButton onClick={resetToNeutral}>Neutral</ActionButton>
          <ActionButton onClick={resetToZero}>Zero 0°</ActionButton>
          <ActionButton onClick={() => mirrorFromSide('l')} title="Mirror Left limbs to Right">
            <FlipHorizontal2 className="h-3 w-3" /> L→R
          </ActionButton>
          <ActionButton onClick={() => mirrorFromSide('r')} title="Mirror Right limbs to Left">
            <FlipHorizontal2 className="h-3 w-3" /> R→L
          </ActionButton>
        </div>
      </div>

      {/* Articulation Sliders */}
      <div className="rounded border border-[#292F36] bg-[#171B20] p-2.5 space-y-2.5">
        <SectionHeader title="Articulation Control (35 DOF)" />
        <div className="flex flex-wrap gap-1">
          {CATEGORIES.map((cat) => (
            <button
              key={cat}
              type="button"
              onClick={() => setActiveCat(cat)}
              className={`rounded px-2 py-0.5 text-[10px] ${
                activeCat === cat
                  ? 'bg-[#76E34D] text-[#090B0D] font-semibold'
                  : 'bg-[#111418] text-[#929BA5] hover:text-[#F2F4F5]'
              }`}
            >
              {cat}
            </button>
          ))}
        </div>

        <div className="space-y-2.5 pt-1">
          {categoryJoints.map((j) => {
            const valDeg = (targetAngles[j.id] ?? j.defaultAngle) * RAD_TO_DEG;
            return (
              <div
                key={j.id}
                onMouseEnter={() => selectJoint(j.id)}
                className="rounded border border-[#292F36]/60 bg-[#111418] p-2"
              >
                <CompactSlider
                  label={j.label}
                  value={valDeg}
                  min={Number((j.minAngle * RAD_TO_DEG).toFixed(1))}
                  max={Number((j.maxAngle * RAD_TO_DEG).toFixed(1))}
                  step={0.5}
                  unit="°"
                  precision={1}
                  testId={`joint-slider-${j.id}`}
                  onChange={(d) => {
                    selectJoint(j.id);
                    setJointAngle(j.id, d * DEG_TO_RAD);
                  }}
                />
              </div>
            );
          })}
        </div>
      </div>
    </div>
  );
}
