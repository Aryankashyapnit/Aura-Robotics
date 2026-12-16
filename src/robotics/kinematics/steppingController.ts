import { create } from 'zustand';
import { createNeutralPose, deg } from '@/robotics/joints/jointConfig';
import { solveFootTargetLegIk } from '@/robotics/kinematics/kinematics';
import { liveFrameState } from '@/robotics/model/liveFrameState';
import { useRobotStore } from '@/stores/useRobotStore';
import { useSimulationStore } from '@/stores/useSimulationStore';
import { useTelemetryStore } from '@/stores/useTelemetryStore';

export type SteppingPhase = 'idle' | 'turning' | 'stepping' | 'settled' | 'stopped' | 'fallen';

export interface Waypoint2D {
  x: number;
  z: number;
}

export interface SteppingState {
  phase: SteppingPhase;
  currentX: number;
  currentZ: number;
  currentYaw: number;
  targetX: number;
  targetZ: number;
  targetYaw: number;
  finalYaw: number | null;
  reverseMode: boolean;
  waypointQueue: Waypoint2D[];
  stepsCompleted: number;
  stanceFoot: 'left' | 'right';
  currentAction: string;

  startStepTo: (
    targetX: number,
    targetZ: number,
    label?: string,
    reverse?: boolean,
    finalYaw?: number | null,
  ) => void;
  startPath: (waypoints: Waypoint2D[], label?: string, finalYaw?: number | null) => void;
  stepRelative: (forwardMeters: number, label?: string) => void;
  turnBy: (deltaYawRad: number, label?: string) => void;
  turnTo: (targetYawRad: number, label?: string) => void;
  returnToStart: () => void;
  stopStepping: (emergency?: boolean) => void;
  setInternalPatch: (patch: Partial<SteppingState>) => void;
}

// Module-level timers avoid per-frame React state updates during stepping cycles
let stepPhaseClockSec = 0;
const STEP_DURATION_SEC = 0.62;
const TURN_STEP_DURATION_SEC = 0.50;
const MAX_STRIDE_METERS = 0.16;
const MAX_TURN_RAD_PER_STEP = 0.44; // ~25 deg per alternating foot step

function normalizeAngle(rad: number): number {
  return Math.atan2(Math.sin(rad), Math.cos(rad));
}

function clampArena(val: number): number {
  return Math.max(-2.4, Math.min(2.4, val));
}

export const useSteppingStore = create<SteppingState>((set, get) => ({
  phase: 'idle',
  currentX: 0,
  currentZ: 0,
  currentYaw: 0,
  targetX: 0,
  targetZ: 0,
  targetYaw: 0,
  finalYaw: null,
  reverseMode: false,
  waypointQueue: [],
  stepsCompleted: 0,
  stanceFoot: 'left',
  currentAction: 'Standing at origin [0.00, 0.00] m',

  setInternalPatch: (patch) => set((s) => ({ ...s, ...patch })),

  startStepTo: (targetX, targetZ, label, reverse = false, finalYaw = null) => {
    const sim = useSimulationStore.getState();
    if (sim.emergencyStopped) return;
    if (sim.simulationMode !== 'kinematic') sim.setSimulationMode('kinematic');
    sim.setClipPlaying(false);
    sim.setPlaying(true);

    const cur = get();
    const clampedX = clampArena(targetX);
    const clampedZ = clampArena(targetZ);
    const dist = Math.hypot(clampedX - cur.currentX, clampedZ - cur.currentZ);

    stepPhaseClockSec = 0;
    if (dist < 0.04) {
      if (finalYaw !== null && Math.abs(normalizeAngle(finalYaw - cur.currentYaw)) > 0.05) {
        set({
          phase: 'turning',
          targetX: clampedX,
          targetZ: clampedZ,
          targetYaw: normalizeAngle(finalYaw),
          finalYaw: null,
          reverseMode: false,
          waypointQueue: [],
          currentAction: `Aligning heading to ${(normalizeAngle(finalYaw) * (180 / Math.PI)).toFixed(0)}°`,
        });
        return;
      }
      useRobotStore.getState().setPose(createNeutralPose());
      set({
        phase: 'settled',
        targetX: clampedX,
        targetZ: clampedZ,
        finalYaw: null,
        reverseMode: false,
        waypointQueue: [],
        currentAction: `Arrived at [${clampedX.toFixed(2)}, ${clampedZ.toFixed(2)}] m`,
      });
      return;
    }

    set({
      phase: 'stepping',
      targetX: clampedX,
      targetZ: clampedZ,
      finalYaw: finalYaw !== null ? normalizeAngle(finalYaw) : null,
      reverseMode: reverse,
      waypointQueue: [],
      currentAction:
        label ??
        `${reverse ? 'Backward' : 'Controlled'} stepping toward [${clampedX.toFixed(2)}, ${clampedZ.toFixed(2)}] m`,
    });
    useTelemetryStore
      .getState()
      .logEvent(
        'info',
        'STEPPING',
        `${reverse ? 'Backward' : 'Forward'} footstep locomotion toward [${clampedX.toFixed(2)}, ${clampedZ.toFixed(2)}] m.`,
      );
  },

  startPath: (waypoints, label, finalYaw = null) => {
    if (waypoints.length === 0) return;
    const sim = useSimulationStore.getState();
    if (sim.emergencyStopped) return;
    if (sim.simulationMode !== 'kinematic') sim.setSimulationMode('kinematic');
    sim.setClipPlaying(false);
    sim.setPlaying(true);

    const [first, ...rest] = waypoints;
    const cur = get();
    const clampedX = clampArena(first!.x);
    const clampedZ = clampArena(first!.z);
    stepPhaseClockSec = 0;

    if (Math.hypot(clampedX - cur.currentX, clampedZ - cur.currentZ) < 0.04 && rest.length === 0) {
      if (finalYaw !== null && Math.abs(normalizeAngle(finalYaw - cur.currentYaw)) > 0.05) {
        set({
          phase: 'turning',
          targetX: clampedX,
          targetZ: clampedZ,
          targetYaw: normalizeAngle(finalYaw),
          finalYaw: null,
          waypointQueue: [],
          currentAction: `Aligning heading to ${(normalizeAngle(finalYaw) * (180 / Math.PI)).toFixed(0)}°`,
        });
        return;
      }
      useRobotStore.getState().setPose(createNeutralPose());
      set({
        phase: 'settled',
        targetX: clampedX,
        targetZ: clampedZ,
        finalYaw: null,
        waypointQueue: [],
        currentAction: `Already at destination [${clampedX.toFixed(2)}, ${clampedZ.toFixed(2)}] m`,
      });
      return;
    }

    set({
      phase: 'stepping',
      targetX: clampedX,
      targetZ: clampedZ,
      finalYaw: finalYaw !== null ? normalizeAngle(finalYaw) : null,
      reverseMode: false,
      waypointQueue: rest.map((w) => ({ x: clampArena(w.x), z: clampArena(w.z) })),
      currentAction:
        label ?? `Navigating ${waypoints.length} A* waypoints to [${waypoints[waypoints.length - 1]!.x.toFixed(2)}, ${waypoints[waypoints.length - 1]!.z.toFixed(2)}] m`,
    });
    useTelemetryStore
      .getState()
      .logEvent('info', 'NAVIGATION', `Executing ${waypoints.length}-waypoint A* locomotion plan.`);
  },

  stepRelative: (forwardMeters, label) => {
    const cur = get();
    const tx = cur.currentX + Math.sin(cur.currentYaw) * forwardMeters;
    const tz = cur.currentZ + Math.cos(cur.currentYaw) * forwardMeters;
    cur.startStepTo(
      tx,
      tz,
      label ??
        `${forwardMeters >= 0 ? 'Walking forward' : 'Walking backward'} ${Math.abs(forwardMeters).toFixed(2)} m`,
      forwardMeters < 0,
      null,
    );
  },

  turnBy: (deltaYawRad, label) => {
    const cur = get();
    cur.turnTo(normalizeAngle(cur.currentYaw + deltaYawRad), label);
  },

  turnTo: (targetYawRad, label) => {
    const sim = useSimulationStore.getState();
    if (sim.emergencyStopped) return;
    if (sim.simulationMode !== 'kinematic') sim.setSimulationMode('kinematic');
    sim.setClipPlaying(false);
    sim.setPlaying(true);

    const cur = get();
    const targetYaw = normalizeAngle(targetYawRad);
    const diff = normalizeAngle(targetYaw - cur.currentYaw);
    stepPhaseClockSec = 0;

    if (Math.abs(diff) < 0.04) {
      useRobotStore.getState().setPose(createNeutralPose());
      set({
        phase: 'settled',
        targetYaw,
        finalYaw: null,
        currentAction: `Aligned to heading ${(targetYaw * (180 / Math.PI)).toFixed(0)}°`,
      });
      return;
    }

    set({
      phase: 'turning',
      targetYaw,
      finalYaw: null,
      waypointQueue: [],
      currentAction:
        label ??
        `Turning ${diff > 0 ? 'left' : 'right'} to ${(targetYaw * (180 / Math.PI)).toFixed(0)}°`,
    });
    useTelemetryStore
      .getState()
      .logEvent('info', 'STEPPING', `Turn-in-place footstep toward ${(targetYaw * (180 / Math.PI)).toFixed(0)}°.`);
  },

  returnToStart: () => {
    get().startStepTo(0, 0, 'Returning via controlled steps to origin [0.00, 0.00] m', false, 0);
  },

  stopStepping: (emergency = false) => {
    stepPhaseClockSec = 0;
    useRobotStore.getState().setPose(createNeutralPose());
    set({
      phase: emergency ? 'stopped' : 'idle',
      waypointQueue: [],
      finalYaw: null,
      reverseMode: false,
      currentAction: emergency ? 'Stepping halted by E-Stop' : 'Stepping stopped',
    });
  },
}));

/**
 * Advances controlled alternating-footstep locomotion (forward, backward, turn-in-place, A* path) inside useFrame.
 * Enforces turn-before-walk alignment and 3-subphase stance/swing gait to minimize foot sliding.
 */
export function stepLocomotionFrame(dt: number): void {
  const st = useSteppingStore.getState();
  if (st.phase !== 'stepping' && st.phase !== 'turning') return;

  const sim = useSimulationStore.getState();
  if (sim.emergencyStopped) {
    st.stopStepping(true);
    return;
  }
  if (!sim.isPlaying) return;

  if (liveFrameState.dynamicFallDetected) {
    stepPhaseClockSec = 0;
    useRobotStore.getState().setPose(createNeutralPose());
    st.setInternalPatch({
      phase: 'fallen',
      waypointQueue: [],
      finalYaw: null,
      currentAction: 'Fall detected during locomotion — halted safely',
    });
    useTelemetryStore.getState().logEvent('error', 'STEPPING', 'Fall detected during stepping; locomotion halted.');
    return;
  }

  // 1) Turn-in-place alternating footstep mode
  if (st.phase === 'turning') {
    const yawDiff = normalizeAngle(st.targetYaw - st.currentYaw);
    if (Math.abs(yawDiff) <= 0.04) {
      stepPhaseClockSec = 0;
      liveFrameState.locomotionPose = { x: st.currentX, z: st.currentZ, yaw: st.targetYaw };
      useRobotStore.getState().setPose(createNeutralPose());
      st.setInternalPatch({
        phase: 'settled',
        currentYaw: st.targetYaw,
        currentAction: `Heading aligned (${(st.targetYaw * (180 / Math.PI)).toFixed(0)}°, ${st.stepsCompleted} steps)`,
      });
      return;
    }

    stepPhaseClockSec += dt * sim.physicsConfig.simSpeed;
    const u = Math.min(1.0, stepPhaseClockSec / TURN_STEP_DURATION_SEC);
    const swingSide: 'left' | 'right' = st.stanceFoot === 'left' ? 'right' : 'left';
    const swingHeight = Math.sin(Math.PI * u) * 0.042;
    const lateralShift = (st.stanceFoot === 'left' ? 0.04 : -0.04) * Math.sin(Math.PI * u);
    const stepYawTotal = Math.max(-MAX_TURN_RAD_PER_STEP, Math.min(MAX_TURN_RAD_PER_STEP, yawDiff));

    let pose = createNeutralPose();
    pose['j_waist_roll'] = lateralShift * 1.3;
    pose['j_l_hip_roll'] = lateralShift * 0.65;
    pose['j_r_hip_roll'] = lateralShift * 0.65;
    const swingSideChar = swingSide === 'left' ? 'l' : 'r';
    pose = solveFootTargetLegIk(swingSideChar, 0, swingHeight, pose);
    pose[swingSide === 'left' ? 'j_l_hip_yaw' : 'j_r_hip_yaw'] = stepYawTotal * (1 - u) * 0.6;

    useRobotStore.getState().setPose(pose);

    const stepFrac = Math.min(1, (dt * sim.physicsConfig.simSpeed) / TURN_STEP_DURATION_SEC);
    const nextYaw = normalizeAngle(st.currentYaw + stepYawTotal * stepFrac);
    liveFrameState.locomotionPose = { x: st.currentX, z: st.currentZ, yaw: nextYaw };

    if (stepPhaseClockSec >= TURN_STEP_DURATION_SEC) {
      stepPhaseClockSec = 0;
      st.setInternalPatch({
        currentYaw: nextYaw,
        stanceFoot: swingSide,
        stepsCompleted: st.stepsCompleted + 1,
      });
    } else {
      st.currentYaw = nextYaw;
    }
    return;
  }

  // 2) Translation stepping (forward, backward, or multi-waypoint A*)
  const dx = st.targetX - st.currentX;
  const dz = st.targetZ - st.currentZ;
  const dist = Math.hypot(dx, dz);

  if (dist <= 0.045) {
    if (st.waypointQueue.length > 0) {
      const [nextWp, ...remaining] = st.waypointQueue;
      stepPhaseClockSec = 0;
      st.setInternalPatch({
        targetX: nextWp!.x,
        targetZ: nextWp!.z,
        waypointQueue: remaining,
        currentAction: `Advancing to waypoint [${nextWp!.x.toFixed(2)}, ${nextWp!.z.toFixed(2)}] m`,
      });
      return;
    }

    if (st.finalYaw !== null && Math.abs(normalizeAngle(st.finalYaw - st.currentYaw)) > 0.05) {
      stepPhaseClockSec = 0;
      st.setInternalPatch({
        phase: 'turning',
        targetYaw: st.finalYaw,
        finalYaw: null,
        currentAction: `Aligning to final heading ${(st.finalYaw * (180 / Math.PI)).toFixed(0)}°`,
      });
      return;
    }

    stepPhaseClockSec = 0;
    liveFrameState.locomotionPose = { x: st.currentX, z: st.currentZ, yaw: st.currentYaw };
    useRobotStore.getState().setPose(createNeutralPose());
    st.setInternalPatch({
      phase: 'settled',
      finalYaw: null,
      reverseMode: false,
      currentAction: `Arrived safely at [${st.currentX.toFixed(2)}, ${st.currentZ.toFixed(2)}] m (${st.stepsCompleted} steps)`,
    });
    return;
  }

  const rawHeading = Math.atan2(dx, dz);
  const desiredYaw = st.reverseMode ? normalizeAngle(rawHeading + Math.PI) : rawHeading;
  const yawDiff = normalizeAngle(desiredYaw - st.currentYaw);

  // Turn-in-place before walking forward when heading error > 21 deg to prevent foot sliding
  if (!st.reverseMode && Math.abs(yawDiff) > 0.36) {
    stepPhaseClockSec += dt * sim.physicsConfig.simSpeed;
    const u = Math.min(1.0, stepPhaseClockSec / TURN_STEP_DURATION_SEC);
    const swingSide: 'left' | 'right' = st.stanceFoot === 'left' ? 'right' : 'left';
    const swingHeight = Math.sin(Math.PI * u) * 0.042;
    const lateralShift = (st.stanceFoot === 'left' ? 0.04 : -0.04) * Math.sin(Math.PI * u);
    const stepYawTotal = Math.max(-MAX_TURN_RAD_PER_STEP, Math.min(MAX_TURN_RAD_PER_STEP, yawDiff));

    let pose = createNeutralPose();
    pose['j_waist_roll'] = lateralShift * 1.3;
    pose['j_l_hip_roll'] = lateralShift * 0.65;
    pose['j_r_hip_roll'] = lateralShift * 0.65;
    pose = solveFootTargetLegIk(swingSide === 'left' ? 'l' : 'r', 0, swingHeight, pose);
    pose[swingSide === 'left' ? 'j_l_hip_yaw' : 'j_r_hip_yaw'] = stepYawTotal * (1 - u) * 0.6;
    useRobotStore.getState().setPose(pose);

    const stepFrac = Math.min(1, (dt * sim.physicsConfig.simSpeed) / TURN_STEP_DURATION_SEC);
    const nextYaw = normalizeAngle(st.currentYaw + stepYawTotal * stepFrac);
    liveFrameState.locomotionPose = { x: st.currentX, z: st.currentZ, yaw: nextYaw };

    if (stepPhaseClockSec >= TURN_STEP_DURATION_SEC) {
      stepPhaseClockSec = 0;
      st.setInternalPatch({
        currentYaw: nextYaw,
        stanceFoot: swingSide,
        stepsCompleted: st.stepsCompleted + 1,
      });
    } else {
      st.currentYaw = nextYaw;
    }
    return;
  }

  stepPhaseClockSec += dt * sim.physicsConfig.simSpeed;
  const u = Math.min(1.0, stepPhaseClockSec / STEP_DURATION_SEC);
  const activeYaw = normalizeAngle(st.currentYaw + Math.max(-0.25, Math.min(0.25, yawDiff)) * u);

  // 3-subphase gait: [0..0.16] double-support weight shift, [0.16..0.86] swing, [0.86..1.0] heel-strike settle
  const swingU = u <= 0.16 ? 0 : u >= 0.86 ? 1 : (u - 0.16) / 0.70;
  const swingSide: 'left' | 'right' = st.stanceFoot === 'left' ? 'right' : 'left';
  const swingHeight = Math.sin(Math.PI * swingU) * 0.055;
  const strideTotal = Math.min(MAX_STRIDE_METERS, dist);
  const dirSign = st.reverseMode ? -1 : 1;
  const swingForward = dirSign * (swingU - 0.5) * strideTotal * 0.90;

  const lateralShift = (st.stanceFoot === 'left' ? 0.042 : -0.042) * Math.sin(Math.PI * u);

  let pose = createNeutralPose();
  pose['j_waist_roll'] = lateralShift * 1.4;
  pose['j_l_hip_roll'] = lateralShift * 0.7;
  pose['j_r_hip_roll'] = lateralShift * 0.7;
  pose['j_waist_pitch'] = deg(st.reverseMode ? -2 : 3);

  const swingSideChar = swingSide === 'left' ? 'l' : 'r';
  const stanceSideChar = st.stanceFoot === 'left' ? 'l' : 'r';
  pose = solveFootTargetLegIk(swingSideChar, swingForward, swingHeight, pose);
  pose = solveFootTargetLegIk(stanceSideChar, -swingForward * 0.45, 0, pose);

  const armSwing = dirSign * (swingSide === 'left' ? 1 : -1) * Math.sin(Math.PI * swingU) * deg(14);
  pose['j_l_shoulder_pitch'] = deg(-6) - armSwing;
  pose['j_r_shoulder_pitch'] = deg(-6) + armSwing;

  useRobotStore.getState().setPose(pose);

  // Advance pelvis strictly during single-support swing phase [0.16..0.86] to synchronize with foot push-off
  const inSwingPhase = u > 0.16 && u < 0.86;
  const stepFrac = inSwingPhase
    ? Math.min(1, (dt * sim.physicsConfig.simSpeed) / (STEP_DURATION_SEC * 0.70))
    : 0;
  const nx = st.currentX + (dx / dist) * strideTotal * stepFrac;
  const nz = st.currentZ + (dz / dist) * strideTotal * stepFrac;
  liveFrameState.locomotionPose = { x: nx, z: nz, yaw: activeYaw };

  if (stepPhaseClockSec >= STEP_DURATION_SEC) {
    stepPhaseClockSec = 0;
    st.setInternalPatch({
      currentX: nx,
      currentZ: nz,
      currentYaw: activeYaw,
      stanceFoot: swingSide,
      stepsCompleted: st.stepsCompleted + 1,
    });
  } else {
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
    targetYaw: 0,
    finalYaw: null,
    reverseMode: false,
    waypointQueue: [],
    stepsCompleted: 0,
    stanceFoot: 'left',
    currentAction: 'Standing at origin [0.00, 0.00] m',
  });
}
