import { create } from 'zustand';
import { createNeutralPose, deg } from '@/robotics/joints/jointConfig';
import { solveFootTargetLegIk } from '@/robotics/kinematics/kinematics';
import { liveFrameState } from '@/robotics/model/liveFrameState';
import { useRobotStore } from '@/stores/useRobotStore';
import { useSimulationStore } from '@/stores/useSimulationStore';
import { useTelemetryStore } from '@/stores/useTelemetryStore';

export type SteppingPhase = 'idle' | 'stepping' | 'settled' | 'stopped';

export interface SteppingState {
  phase: SteppingPhase;
  currentX: number;
  currentZ: number;
  currentYaw: number;
  targetX: number;
  targetZ: number;
  stepsCompleted: number;
  stanceFoot: 'left' | 'right';
  currentAction: string;

  startStepTo: (targetX: number, targetZ: number, label?: string) => void;
  returnToStart: () => void;
  stopStepping: (emergency?: boolean) => void;
  setInternalPatch: (patch: Partial<SteppingState>) => void;
}

// Module-level timers avoid per-frame React state updates during stepping cycles
let stepPhaseClockSec = 0;
const STEP_DURATION_SEC = 0.65;
const MAX_STRIDE_METERS = 0.16;

export const useSteppingStore = create<SteppingState>((set, get) => ({
  phase: 'idle',
  currentX: 0,
  currentZ: 0,
  currentYaw: 0,
  targetX: 0,
  targetZ: 0,
  stepsCompleted: 0,
  stanceFoot: 'left',
  currentAction: 'Standing at origin [0.00, 0.00] m',

  setInternalPatch: (patch) => set((s) => ({ ...s, ...patch })),

  startStepTo: (targetX, targetZ, label) => {
    const sim = useSimulationStore.getState();
    if (sim.emergencyStopped) return;
    if (sim.simulationMode !== 'kinematic') sim.setSimulationMode('kinematic');
    sim.setClipPlaying(false);
    sim.setPlaying(true);

    const cur = get();
    const clampedX = Math.max(-2.2, Math.min(2.2, targetX));
    const clampedZ = Math.max(-2.2, Math.min(2.2, targetZ));
    const dist = Math.hypot(clampedX - cur.currentX, clampedZ - cur.currentZ);

    stepPhaseClockSec = 0;
    if (dist < 0.04) {
      useRobotStore.getState().setPose(createNeutralPose());
      set({
        phase: 'settled',
        targetX: clampedX,
        targetZ: clampedZ,
        currentAction: `Already at destination [${clampedX.toFixed(2)}, ${clampedZ.toFixed(2)}] m`,
      });
      return;
    }

    set({
      phase: 'stepping',
      targetX: clampedX,
      targetZ: clampedZ,
      currentAction: label ?? `Stepping toward [${clampedX.toFixed(2)}, ${clampedZ.toFixed(2)}] m`,
    });
    useTelemetryStore
      .getState()
      .logEvent('info', 'STEPPING', `Controlled footstep locomotion toward [${clampedX.toFixed(2)}, ${clampedZ.toFixed(2)}] m.`);
  },

  returnToStart: () => {
    get().startStepTo(0, 0, 'Returning via controlled steps to origin [0.00, 0.00] m');
  },

  stopStepping: (emergency = false) => {
    stepPhaseClockSec = 0;
    useRobotStore.getState().setPose(createNeutralPose());
    set({
      phase: emergency ? 'stopped' : 'idle',
      currentAction: emergency ? 'Stepping halted by E-Stop' : 'Stepping stopped',
    });
  },
}));

/**
 * Advances controlled alternating-footstep locomotion inside useFrame.
 * Uses single-support COM lateral weight shift + foot-target IK swing arc before advancing pelvis XZ.
 */
export function stepLocomotionFrame(dt: number): void {
  const st = useSteppingStore.getState();
  if (st.phase !== 'stepping') return;

  const sim = useSimulationStore.getState();
  if (sim.emergencyStopped) {
    st.stopStepping(true);
    return;
  }
  if (!sim.isPlaying) return;

  const dx = st.targetX - st.currentX;
  const dz = st.targetZ - st.currentZ;
  const dist = Math.hypot(dx, dz);

  if (dist <= 0.045) {
    stepPhaseClockSec = 0;
    liveFrameState.locomotionPose = { x: st.currentX, z: st.currentZ, yaw: st.currentYaw };
    useRobotStore.getState().setPose(createNeutralPose());
    st.setInternalPatch({
      phase: 'settled',
      currentAction: `Arrived safely at [${st.currentX.toFixed(2)}, ${st.currentZ.toFixed(2)}] m (${st.stepsCompleted} steps)`,
    });
    return;
  }

  stepPhaseClockSec += dt * sim.physicsConfig.simSpeed;
  const u = Math.min(1.0, stepPhaseClockSec / STEP_DURATION_SEC);

  // Heading yaw (clamped smoothly toward target direction when moving forward/side)
  const desiredYaw = Math.abs(dz) > 0.05 || Math.abs(dx) > 0.05 ? Math.atan2(dx, dz) : st.currentYaw;
  const yawDiff = Math.atan2(Math.sin(desiredYaw - st.currentYaw), Math.cos(desiredYaw - st.currentYaw));
  const yawStep = Math.max(-0.35, Math.min(0.35, yawDiff)) * u;
  const activeYaw = st.currentYaw + yawStep;

  const swingSide: 'left' | 'right' = st.stanceFoot === 'left' ? 'right' : 'left';
  const swingHeight = Math.sin(Math.PI * u) * 0.055;
  const strideTotal = Math.min(MAX_STRIDE_METERS, dist);
  const swingForward = (u - 0.5) * strideTotal * 0.85;

  // Lateral weight shift onto stance foot so COM remains within support polygon during single support
  const lateralShift = (st.stanceFoot === 'left' ? 0.042 : -0.042) * Math.sin(Math.PI * u);

  let pose = createNeutralPose();
  pose['j_waist_roll'] = lateralShift * 1.4;
  pose['j_l_hip_roll'] = lateralShift * 0.7;
  pose['j_r_hip_roll'] = lateralShift * 0.7;
  pose['j_waist_pitch'] = deg(3);

  // Swing foot lifts and swings forward using analytic 2-link leg IK; stance foot flexes slightly
  const swingSideChar = swingSide === 'left' ? 'l' : 'r';
  const stanceSideChar = st.stanceFoot === 'left' ? 'l' : 'r';
  pose = solveFootTargetLegIk(swingSideChar, swingForward, swingHeight, pose);
  pose = solveFootTargetLegIk(stanceSideChar, -swingForward * 0.35, 0, pose);

  // Gentle counter-swing arms for natural momentum balance
  const armSwing = (swingSide === 'left' ? 1 : -1) * Math.sin(Math.PI * u) * deg(14);
  pose['j_l_shoulder_pitch'] = deg(-6) - armSwing;
  pose['j_r_shoulder_pitch'] = deg(-6) + armSwing;

  useRobotStore.getState().setPose(pose);

  // Smoothly interpolate pelvis horizontal advance over step
  const stepFrac = Math.min(1, (dt * sim.physicsConfig.simSpeed) / STEP_DURATION_SEC);
  const nx = st.currentX + (dx / dist) * strideTotal * stepFrac;
  const nz = st.currentZ + (dz / dist) * strideTotal * stepFrac;
  liveFrameState.locomotionPose = { x: nx, z: nz, yaw: activeYaw };

  if (stepPhaseClockSec >= STEP_DURATION_SEC) {
    stepPhaseClockSec = 0;
    const nextStance = swingSide;
    st.setInternalPatch({
      currentX: nx,
      currentZ: nz,
      currentYaw: activeYaw,
      stanceFoot: nextStance,
      stepsCompleted: st.stepsCompleted + 1,
    });
  } else {
    // Keep internal coordinates synced cleanly without excessive React updates
    st.currentX = nx;
    st.currentZ = nz;
    st.currentYaw = activeYaw;
  }
}

export function resetLocomotionToOrigin(): void {
  stepPhaseClockSec = 0;
  liveFrameState.locomotionPose = { x: 0, z: 0, yaw: 0 };
  useSteppingStore.setState({
    phase: 'idle',
    currentX: 0,
    currentZ: 0,
    currentYaw: 0,
    targetX: 0,
    targetZ: 0,
    stepsCompleted: 0,
    stanceFoot: 'left',
    currentAction: 'Standing at origin [0.00, 0.00] m',
  });
}
