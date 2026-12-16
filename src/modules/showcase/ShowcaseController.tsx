import { useEffect, useRef, useState } from 'react';
import { Film, X } from 'lucide-react';
import {
  BUILTIN_POSE_PRESETS,
  createNeutralPose,
} from '@/robotics/joints/jointConfig';
import { solveArmInverseKinematics } from '@/robotics/kinematics/kinematics';
import { useManipulationStore } from '@/robotics/manipulation/manipulationController';
import {
  registerVisionFrameConsumer,
  showcaseCameraOverride,
} from '@/robotics/model/liveFrameState';
import { useRobotStore } from '@/stores/useRobotStore';
import { useSimulationStore } from '@/stores/useSimulationStore';
import { useTelemetryStore } from '@/stores/useTelemetryStore';
import { useUiStore } from '@/stores/useUiStore';

interface ShowcaseChapter {
  id: string;
  title: string;
  subtitle: string;
  startSec: number;
  endSec: number;
}

const CHAPTERS: ShowcaseChapter[] = [
  {
    id: 'intro',
    title: '01 · AURA MK-04 Autonomous Humanoid',
    subtitle: 'Conceptual 1.75 m · 65 kg · 35-DOF sculpted humanoid with MuJoCo, A* Nav & Voice AI',
    startSec: 0,
    endSec: 3.0,
  },
  {
    id: 'orbit',
    title: '02 · 360° Mechanical Inspection',
    subtitle: 'Curved composite armor, rotary harmonic actuators, ball bearings & braided harnesses',
    startSec: 3.0,
    endSec: 7.5,
  },
  {
    id: 'exploded',
    title: '03 · Exploded CAD Anatomy (73 Assemblies)',
    subtitle: '0% → 85% directional assembly separation preserving local coordinate frames',
    startSec: 7.5,
    endSec: 12.0,
  },
  {
    id: 'articulation',
    title: '04 · 35-DOF Joint Articulation',
    subtitle: 'Velocity-bounded smooth actuation across neck, torso, 7-DOF arms & multi-phalanx fingers',
    startSec: 12.0,
    endSec: 15.5,
  },
  {
    id: 'squat',
    title: '05 · Grounded Squat Mechanics',
    subtitle: 'Analytic leg flexion lowering pelvis smoothly while keeping soles planted at Y = 0.000 m',
    startSec: 15.5,
    endSec: 19.0,
  },
  {
    id: 'vision',
    title: '06 · First-Person Head Optics & Pixel CV',
    subtitle: 'Head-mounted RGB camera with Ground-Truth OBB projection & chromatic RGB pixel CV',
    startSec: 19.0,
    endSec: 22.5,
  },
  {
    id: 'reach',
    title: '07 · Damped Least Squares Arm IK',
    subtitle: 'Real-time 3D inverse kinematics reaching toward workbench calibration target',
    startSec: 22.5,
    endSec: 25.5,
  },
  {
    id: 'pick_place',
    title: '08 · Pick-and-Place Manipulation',
    subtitle: 'Collision-validated grasp proximity check, kinematic carry & hollow container drop verification',
    startSec: 25.5,
    endSec: 32.5,
  },
  {
    id: 'telemetry',
    title: '09 · Live Engineering Telemetry',
    subtitle: 'Measured FPS, physics cadence, real COM support margin & contact states',
    startSec: 32.5,
    endSec: 36.5,
  },
];

const TOTAL_DURATION_SEC = 36.5;

function exitShowcaseSession() {
  showcaseCameraOverride.active = null;
  useUiStore.getState().setShowcaseActive(false);
  useUiStore.getState().setFlag('showStability', false);
  useRobotStore.getState().setExplodedFactor(0);
  useManipulationStore.getState().cancelManipulation(false);
  useSimulationStore.getState().setClipPlaying(false);
  useRobotStore.getState().resetToNeutral();
  useUiStore.getState().setEnvironment('dark_studio');
  useUiStore.getState().triggerCameraReset();
  if (typeof document !== 'undefined' && document.fullscreenElement) {
    document.exitFullscreen?.().catch(() => {});
  }
  useTelemetryStore.getState().logEvent('info', 'SHOWCASE', 'Exited Showcase Mode cleanly.');
  requestAnimationFrame(() => window.dispatchEvent(new Event('resize')));
}

export function ShowcaseController() {
  const showcaseActive = useUiStore((s) => s.showcaseActive);
  if (!showcaseActive) return null;
  return <ActiveShowcaseSession />;
}

function ActiveShowcaseSession() {
  const latest = useTelemetryStore((s) => s.latest);

  const [elapsedSec, setElapsedSec] = useState(0);
  const triggeredStagesRef = useRef<Set<string>>(new Set());
  const visionPipRef = useRef<HTMLCanvasElement | null>(null);

  useEffect(() => {
    triggeredStagesRef.current.clear();
    const sim = useSimulationStore.getState();
    sim.setSimulationMode('kinematic');
    sim.clearEmergencyStop();
    sim.setPlaying(true);
    sim.setClipPlaying(false);
    useRobotStore.getState().setExplodedFactor(0);
    useRobotStore.getState().resetToNeutral();
    useUiStore.getState().setEnvironment('dark_studio');
    requestAnimationFrame(() => window.dispatchEvent(new Event('resize')));

    if (typeof document !== 'undefined' && !document.fullscreenElement) {
      document.documentElement.requestFullscreen?.().catch(() => {});
    }

    const onKeyDown = (e: KeyboardEvent) => {
      if (e.key === 'Escape') {
        e.preventDefault();
        exitShowcaseSession();
      }
    };
    window.addEventListener('keydown', onKeyDown);

    const startMs = performance.now();
    const timer = window.setInterval(() => {
      const t = (performance.now() - startMs) / 1000;
      const loopedT = t >= TOTAL_DURATION_SEC ? TOTAL_DURATION_SEC : t;
      setElapsedSec(loopedT);

      const chapter =
        CHAPTERS.find((c) => loopedT >= c.startSec && loopedT < c.endSec) ??
        CHAPTERS[CHAPTERS.length - 1]!;

      // Camera Choreography
      if (chapter.id === 'intro') {
        const u = loopedT / 3.0;
        showcaseCameraOverride.active = {
          position: [2.1 - u * 0.65, 1.55 - u * 0.25, 2.7 - u * 0.65],
          target: [0, 1.0, 0],
        };
      } else if (chapter.id === 'orbit') {
        const ang = ((loopedT - 3.0) / 4.5) * Math.PI * 2 + 0.55;
        showcaseCameraOverride.active = {
          position: [Math.sin(ang) * 2.15, 1.25, Math.cos(ang) * 2.15],
          target: [0, 0.96, 0],
        };
      } else if (chapter.id === 'exploded') {
        const u = (loopedT - 7.5) / 4.5;
        const factor = u < 0.5 ? u * 2 * 0.85 : (1 - (u - 0.5) * 2) * 0.85;
        useRobotStore.getState().setExplodedFactor(Math.max(0, factor));
        showcaseCameraOverride.active = { position: [1.85, 1.38, 2.25], target: [0, 0.98, 0] };
      } else if (chapter.id === 'articulation') {
        useRobotStore.getState().setExplodedFactor(0);
        showcaseCameraOverride.active = { position: [1.35, 1.35, 2.1], target: [0, 1.08, 0.05] };
      } else if (chapter.id === 'squat') {
        showcaseCameraOverride.active = { position: [1.65, 0.82, 1.95], target: [0, 0.55, 0.05] };
      } else if (chapter.id === 'vision') {
        showcaseCameraOverride.active = { position: [1.35, 1.48, 1.75], target: [0, 0.98, 0.35] };
      } else if (chapter.id === 'reach' || chapter.id === 'pick_place') {
        showcaseCameraOverride.active = { position: [1.22, 1.28, 1.48], target: [-0.04, 0.78, 0.45] };
      } else if (chapter.id === 'telemetry') {
        showcaseCameraOverride.active = { position: [1.74, 1.44, 2.38], target: [0, 0.96, 0.04] };
      }

      // Trigger discrete stage robot actions once
      if (!triggeredStagesRef.current.has(chapter.id)) {
        triggeredStagesRef.current.add(chapter.id);
        if (chapter.id === 'articulation') {
          useSimulationStore.getState().setActiveClip('clip_wave');
          useSimulationStore.getState().setPlaybackTime(0);
          useSimulationStore.getState().setClipPlaying(true);
        } else if (chapter.id === 'squat') {
          useSimulationStore.getState().setClipPlaying(false);
          useUiStore.getState().setFlag('showStability', true);
          const squat = BUILTIN_POSE_PRESETS.find((p) => p.id === 'pose_squat');
          if (squat) useRobotStore.getState().setPose(squat.angles);
        } else if (chapter.id === 'vision') {
          useUiStore.getState().setFlag('showStability', false);
          useUiStore.getState().setEnvironment('white_lab');
          useRobotStore.getState().setPose({
            ...createNeutralPose(),
            j_neck_pitch: 0.28,
          });
        } else if (chapter.id === 'reach') {
          const res = solveArmInverseKinematics({
            arm: 'right',
            target: [-0.20, 0.89, 0.43],
            initialPose: createNeutralPose(),
            includeWaist: true,
            wristAlignDown: true,
            maxIterations: 70,
          });
          useRobotStore.getState().setPose(res.pose);
        } else if (chapter.id === 'pick_place') {
          useSimulationStore.getState().resetPlaygroundObjects();
          useManipulationStore.getState().startPickAndPlace('obj_red_cube', 'obj_target_bin', 'right');
        } else if (chapter.id === 'telemetry') {
          useUiStore.getState().setFlag('showStability', true);
        }
      }

      if (t >= TOTAL_DURATION_SEC) {
        window.clearInterval(timer);
      }
    }, 80);

    return () => {
      window.removeEventListener('keydown', onKeyDown);
      window.clearInterval(timer);
      showcaseCameraOverride.active = null;
    };
  }, []);

  // Update optional Vision PIP canvas during Stage 06
  useEffect(() => {
    registerVisionFrameConsumer((offscreen) => {
      const dst = visionPipRef.current;
      if (!dst) return;
      if (dst.width !== offscreen.width || dst.height !== offscreen.height) {
        dst.width = offscreen.width;
        dst.height = offscreen.height;
      }
      dst.getContext('2d')?.drawImage(offscreen, 0, 0);
    });
    return () => registerVisionFrameConsumer(null);
  }, []);

  const activeChapter =
    CHAPTERS.find((c) => elapsedSec >= c.startSec && elapsedSec < c.endSec) ??
    CHAPTERS[CHAPTERS.length - 1]!;
  const overallPct = Math.min(100, Math.round((elapsedSec / TOTAL_DURATION_SEC) * 100));

  return (
    <div
      className="pointer-events-none fixed inset-0 z-50 flex flex-col justify-between p-4"
      data-testid="showcase-overlay"
    >
      {/* Top Cinematic Header + Instant Exit */}
      <div className="flex items-start justify-between gap-4">
        <div className="pointer-events-auto rounded border border-[#292F36] bg-[#090B0D]/90 px-4 py-2.5 backdrop-blur-sm">
          <div className="flex items-center gap-2">
            <Film className="h-4 w-4 text-[#76E34D]" />
            <span className="font-mono text-[11px] font-semibold tracking-wider text-[#76E34D] uppercase">
              AURA MK-02 · Cinematic Showcase
            </span>
          </div>
          <div className="mt-1 text-base font-bold text-[#F2F4F5]">{activeChapter.title}</div>
          <div className="text-xs text-[#929BA5]">{activeChapter.subtitle}</div>
        </div>

        <button
          type="button"
          data-testid="showcase-exit-btn"
          onClick={exitShowcaseSession}
          className="pointer-events-auto inline-flex items-center gap-1.5 rounded border border-[#EF5350]/60 bg-[#090B0D]/92 px-3 py-1.5 text-xs font-medium text-[#F2F4F5] hover:bg-[#EF5350]/20"
        >
          <X className="h-3.5 w-3.5 text-[#EF5350]" />
          Exit Showcase (ESC)
        </button>
      </div>

      {/* Bottom Telemetry Bar + Optional Vision PIP */}
      <div className="flex items-end justify-between gap-4">
        <div className="pointer-events-auto w-full max-w-2xl rounded border border-[#292F36] bg-[#090B0D]/90 p-3">
          <div className="flex flex-wrap items-center justify-between gap-3 font-mono text-[11px] text-[#929BA5]">
            <span>
              FPS: <strong className="text-[#76E34D]">{latest ? latest.fps.toFixed(1) : '--'}</strong>
            </span>
            <span>
              COM:{' '}
              <strong className="text-[#F2F4F5]">
                {latest ? `[${latest.comX.toFixed(2)}, ${latest.comY.toFixed(2)}, ${latest.comZ.toFixed(2)}] m` : '--'}
              </strong>
            </span>
            <span>
              R-HAND:{' '}
              <strong className="text-[#F2F4F5]">
                {latest
                  ? `[${latest.rightHandX.toFixed(2)}, ${latest.rightHandY.toFixed(2)}, ${latest.rightHandZ.toFixed(2)}] m`
                  : '--'}
              </strong>
            </span>
            <span>
              STATUS:{' '}
              <strong className="text-[#76E34D]">
                {latest?.leftFootContact && latest?.rightFootContact ? 'DUAL FOOT CONTACT' : 'ACTIVE MOTION'}
              </strong>
            </span>
          </div>
          <div className="mt-2 h-1.5 w-full overflow-hidden rounded bg-[#171B20]">
            <div
              className="h-full bg-[#76E34D] transition-[width] duration-100"
              style={{ width: `${overallPct}%` }}
            />
          </div>
        </div>

        {activeChapter.id === 'vision' && (
          <div className="pointer-events-auto hidden sm:block overflow-hidden rounded border border-[#76E34D]/60 bg-[#090B0D]">
            <div className="border-b border-[#292F36] px-2 py-0.5 font-mono text-[9px] text-[#76E34D]">
              HEAD OPTICS · SIMULATED GROUND-TRUTH
            </div>
            <canvas ref={visionPipRef} className="h-28 w-44 block" />
          </div>
        )}
      </div>
    </div>
  );
}
