import { useEffect, useRef, useState } from 'react';
import { Camera, Crosshair, Download } from 'lucide-react';
import { registerVisionFrameConsumer, liveFrameState } from '@/robotics/model/liveFrameState';
import { DEG_TO_RAD, RAD_TO_DEG } from '@/robotics/joints/jointConfig';
import { useRobotStore } from '@/stores/useRobotStore';
import { useSimulationStore } from '@/stores/useSimulationStore';
import { useUiStore } from '@/stores/useUiStore';
import { ActionButton, CompactSlider, SectionHeader } from '@/components/ui/EngineeringControls';
import type { DetectedSceneObject } from '@/types/robotics';
import type { ImagePixelDetection } from '@/robotics/sensors/imageObjectDetector';

export function VisionLabModule() {
  const vision = useUiStore((s) => s.vision);
  const setVision = useUiStore((s) => s.setVision);
  const requestFrameCapture = useUiStore((s) => s.requestFrameCapture);
  const capturedFrameUrl = useUiStore((s) => s.capturedFrameUrl);

  const targetAngles = useRobotStore((s) => s.targetAngles);
  const setJointAngle = useRobotStore((s) => s.setJointAngle);
  const playgroundObjects = useSimulationStore((s) => s.playgroundObjects);

  const displayCanvasRef = useRef<HTMLCanvasElement | null>(null);
  const [detections, setDetections] = useState<DetectedSceneObject[]>([]);
  const [pixelDetections, setPixelDetections] = useState<ImagePixelDetection[]>([]);

  useEffect(() => {
    registerVisionFrameConsumer((offscreen) => {
      const dst = displayCanvasRef.current;
      if (!dst) return;
      if (dst.width !== offscreen.width || dst.height !== offscreen.height) {
        dst.width = offscreen.width;
        dst.height = offscreen.height;
      }
      const ctx = dst.getContext('2d');
      if (ctx) {
        ctx.drawImage(offscreen, 0, 0);
      }
      setDetections([...liveFrameState.headDetections]);
      setPixelDetections([...liveFrameState.pixelDetections]);
    });
    return () => registerVisionFrameConsumer(null);
  }, []);

  const yawDeg = (targetAngles['j_neck_yaw'] ?? 0) * RAD_TO_DEG;
  const pitchDeg = (targetAngles['j_neck_pitch'] ?? 0) * RAD_TO_DEG;

  return (
    <div className="space-y-3">
      <div className="rounded border border-[#292F36] bg-[#171B20] p-2.5 space-y-2">
        <SectionHeader
          title="Head-Mounted Camera Feed"
          right={
            <span className="font-mono text-[10px] text-[#76E34D]">
              {vision.width}×{vision.height} · {vision.mode.toUpperCase()}
            </span>
          }
        />

        {/* First-person camera screen + projected ground-truth bounding boxes */}
        <div className="relative overflow-hidden rounded border border-[#292F36] bg-[#090B0D]">
          <canvas
            ref={displayCanvasRef}
            width={vision.width}
            height={vision.height}
            data-testid="vision-feed-canvas"
            className="block w-full h-auto aspect-[16/10]"
          />

          {vision.showGroundTruthBoxes &&
            detections.map((det, idx) => {
              const shortTag = det.label
                .replace('Target Tote Container', 'Tote Bin')
                .replace('Amber Payload Block', 'Amber Block')
                .replace('Red Calibration Cube', 'Red Cube')
                .replace('Green Target Sphere', 'Green Sphere')
                .replace('Inspection Workbench', 'Workbench');
              return (
                <div
                  key={det.id}
                  style={{
                    left: `${det.bbox2d[0] * 100}%`,
                    top: `${det.bbox2d[1] * 100}%`,
                    width: `${det.bbox2d[2] * 100}%`,
                    height: `${det.bbox2d[3] * 100}%`,
                  }}
                  className="pointer-events-none absolute border border-[#76E34D] bg-[#76E34D]/5"
                >
                  <span
                    className={`absolute ${
                      idx % 2 === 1 ? '-bottom-3.5' : '-top-3.5'
                    } left-0 whitespace-nowrap rounded bg-[#090B0D]/92 px-1 font-mono text-[8.5px] leading-tight text-[#76E34D]`}
                  >
                    {shortTag} ({det.distanceMeters.toFixed(2)}m)
                  </span>
                </div>
              );
            })}

          {vision.showPixelCvBoxes &&
            vision.mode === 'rgb' &&
            pixelDetections.map((cv) => (
              <div
                key={cv.id}
                style={{
                  left: `${cv.bbox2d[0] * 100}%`,
                  top: `${cv.bbox2d[1] * 100}%`,
                  width: `${cv.bbox2d[2] * 100}%`,
                  height: `${cv.bbox2d[3] * 100}%`,
                }}
                className="pointer-events-none absolute border border-dashed border-[#38BDF8] bg-[#38BDF8]/10"
              >
                <span className="absolute -bottom-3.5 right-0 whitespace-nowrap rounded bg-[#090B0D]/92 px-1 font-mono text-[8px] text-[#38BDF8]">
                  CV: {cv.colorClass.toUpperCase()} ({cv.pixelArea}px²)
                </span>
              </div>
            ))}

          <div className="pointer-events-none absolute bottom-1 right-1 rounded bg-[#090B0D]/80 px-1.5 py-0.5 font-mono text-[9px] text-[#929BA5]">
            {vision.mode === 'depth'
              ? `SIM DEPTH [0.16–6.5m]${liveFrameState.centerDepthMeters != null ? ` · CTR ${liveFrameState.centerDepthMeters.toFixed(2)}m` : ''}`
              : 'SIMULATED GROUND-TRUTH LABELS'}
          </div>
        </div>

        <div className="grid grid-cols-2 gap-1.5">
          <button
            type="button"
            onClick={() => setVision({ mode: 'rgb' })}
            className={`rounded border px-2 py-1 text-[11px] ${
              vision.mode === 'rgb'
                ? 'border-[#76E34D] bg-[#76E34D]/15 text-[#76E34D] font-medium'
                : 'border-[#292F36] bg-[#111418] text-[#929BA5]'
            }`}
          >
            RGB Feed
          </button>
          <button
            type="button"
            onClick={() => setVision({ mode: 'depth' })}
            className={`rounded border px-2 py-1 text-[11px] ${
              vision.mode === 'depth'
                ? 'border-[#76E34D] bg-[#76E34D]/15 text-[#76E34D] font-medium'
                : 'border-[#292F36] bg-[#111418] text-[#929BA5]'
            }`}
          >
            Depth Buffer
          </button>
        </div>

        <ActionButton
          variant="primary"
          className="w-full"
          onClick={requestFrameCapture}
          data-testid="vision-capture-btn"
        >
          <Camera className="h-3.5 w-3.5" /> Capture Frame
        </ActionButton>
      </div>

      {/* Camera Parameters & Neck Orientation */}
      <div className="rounded border border-[#292F36] bg-[#171B20] p-2.5 space-y-2.5">
        <SectionHeader
          title="Optics & Head Gimbal"
          right={
            <div className="flex gap-1">
              <button
                type="button"
                onClick={() => {
                  setJointAngle('j_neck_yaw', 0);
                  setJointAngle('j_neck_pitch', 15 * DEG_TO_RAD);
                }}
                className="rounded border border-[#292F36] bg-[#111418] px-1.5 py-0.5 text-[9px] text-[#76E34D] hover:border-[#76E34D]"
              >
                Workbench
              </button>
              <button
                type="button"
                onClick={() => {
                  setJointAngle('j_neck_yaw', 0);
                  setJointAngle('j_neck_pitch', 0);
                }}
                className="rounded border border-[#292F36] bg-[#111418] px-1.5 py-0.5 text-[9px] text-[#929BA5] hover:text-[#F2F4F5]"
              >
                Reset
              </button>
            </div>
          }
        />
        <CompactSlider
          label="Field of View"
          value={vision.fov}
          min={35}
          max={100}
          step={1}
          unit="°"
          precision={0}
          onChange={(fov) => setVision({ fov })}
        />
        <CompactSlider
          label="Neck Yaw"
          value={yawDeg}
          min={-70}
          max={70}
          step={1}
          unit="°"
          precision={1}
          onChange={(d) => setJointAngle('j_neck_yaw', d * DEG_TO_RAD)}
        />
        <CompactSlider
          label="Neck Pitch"
          value={pitchDeg}
          min={-32}
          max={38}
          step={1}
          unit="°"
          precision={1}
          onChange={(d) => setJointAngle('j_neck_pitch', d * DEG_TO_RAD)}
        />

        <div className="flex items-center justify-between text-[11px]">
          <span className="text-[#929BA5]">Resolution</span>
          <select
            aria-label="Camera Resolution"
            value={`${vision.width}x${vision.height}`}
            onChange={(e) => {
              const [w, h] = e.target.value.split('x').map(Number);
              if (w && h) setVision({ width: w, height: h });
            }}
            className="rounded border border-[#292F36] bg-[#090B0D] px-2 py-0.5 font-mono text-[11px] text-[#F2F4F5]"
          >
            <option value="320x200">320 × 200</option>
            <option value="480x300">480 × 300</option>
            <option value="640x400">640 × 400</option>
          </select>
        </div>

        <label className="flex items-center gap-2 text-[11px] text-[#929BA5] cursor-pointer">
          <input
            type="checkbox"
            checked={vision.showGroundTruthBoxes}
            onChange={(e) => setVision({ showGroundTruthBoxes: e.target.checked })}
            className="accent-[#76E34D]"
          />
          Show Simulated Ground-Truth Bounding Boxes
        </label>

        <label className="flex items-center gap-2 text-[11px] text-[#929BA5] cursor-pointer">
          <input
            type="checkbox"
            checked={vision.showPixelCvBoxes}
            onChange={(e) => setVision({ showPixelCvBoxes: e.target.checked })}
            className="accent-[#38BDF8]"
          />
          Show Image Pixel CV Detector (RGB Segmentation)
        </label>

        <div className="flex items-center justify-between gap-2 pt-1 text-[11px]">
          <span className="inline-flex items-center gap-1 text-[#929BA5]">
            <Crosshair className="h-3 w-3 text-[#76E34D]" /> Track Target
          </span>
          <select
            aria-label="Head Target Tracking"
            value={vision.trackingTargetId ?? ''}
            onChange={(e) => setVision({ trackingTargetId: e.target.value || null })}
            className="max-w-[140px] rounded border border-[#292F36] bg-[#090B0D] px-2 py-0.5 font-mono text-[10px] text-[#F2F4F5]"
          >
            <option value="">Manual Gimbal</option>
            {playgroundObjects
              .filter((o) => o.type !== 'chair')
              .map((o) => (
                <option key={o.id} value={o.id}>
                  {o.name}
                </option>
              ))}
          </select>
        </div>
      </div>

      {/* Image-Based Pixel CV Detections */}
      <div className="rounded border border-[#292F36] bg-[#171B20] p-2.5 space-y-1.5">
        <SectionHeader title={`Image Pixel CV Detections (${pixelDetections.length})`} />
        <p className="text-[10px] text-[#929BA5]">
          Segmented directly from rendered RGB camera pixels (chromatic connected components, zero scene metadata or fabricated confidence scores).
        </p>
        {pixelDetections.length === 0 ? (
          <div className="text-[11px] text-[#929BA5]">
            {vision.mode === 'depth'
              ? 'Switch to RGB Feed for chromatic pixel segmentation.'
              : 'No chromatic blobs above threshold in camera frame.'}
          </div>
        ) : (
          <div className="space-y-1">
            {pixelDetections.map((cv) => (
              <div
                key={cv.id}
                className="flex items-center justify-between rounded border border-[#292F36]/70 bg-[#111418] px-2 py-1 text-[11px]"
              >
                <span className="text-[#F2F4F5]">{cv.label}</span>
                <span className="font-mono text-[#38BDF8]">{cv.pixelArea} px²</span>
              </div>
            ))}
          </div>
        )}
      </div>

      {/* Scene Objects in View */}
      <div className="rounded border border-[#292F36] bg-[#171B20] p-2.5 space-y-1.5">
        <SectionHeader title={`Visible Objects (${detections.length})`} />
        <p className="text-[10px] text-[#929BA5]">
          Bounding boxes are projected from 3D scene metadata (Simulated Ground-Truth Perception),
          not neural CV confidence inference.
        </p>
        {detections.length === 0 ? (
          <div className="text-[11px] text-[#929BA5]">No scene props inside camera frustum.</div>
        ) : (
          <div className="space-y-1">
            {detections.map((d) => (
              <div
                key={d.id}
                className="flex items-center justify-between rounded border border-[#292F36]/70 bg-[#111418] px-2 py-1 text-[11px]"
              >
                <span className="text-[#F2F4F5]">{d.label}</span>
                <span className="font-mono text-[#76E34D]">{d.distanceMeters.toFixed(2)} m</span>
              </div>
            ))}
          </div>
        )}
      </div>

      {capturedFrameUrl && (
        <div
          className="rounded border border-[#292F36] bg-[#171B20] p-2.5 space-y-1.5"
          data-testid="vision-captured-frame"
        >
          <SectionHeader
            title="Captured Frame"
            right={
              <a
                href={capturedFrameUrl}
                download="aura-head-cam-capture.png"
                className="inline-flex items-center gap-1 text-[10px] text-[#76E34D] hover:underline"
              >
                <Download className="h-3 w-3" /> Save PNG
              </a>
            }
          />
          <img
            src={capturedFrameUrl}
            alt="Captured head camera frame"
            className="w-full rounded border border-[#292F36]"
          />
        </div>
      )}
    </div>
  );
}
