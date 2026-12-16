import { create } from 'zustand';
import { clampJointAngle, clampPose } from '@/robotics/joints/jointConfig';
import { worldToRobotLocal } from '@/robotics/kinematics/kinematics';
import { NAV_WAYPOINTS, buildObstacleMap, planAStarPath } from '@/robotics/navigation/aStarPlanner';
import { planMissionCommand, splitMissionCommands, type CommandExecutionReport, type PlannedAction } from '@/robotics/mission/commandPipeline';
import { useManipulationStore } from '@/robotics/manipulation/manipulationController';
import { useSteppingStore } from '@/robotics/kinematics/steppingController';
import { getLivePlaygroundObjects, liveFrameState } from '@/robotics/model/liveFrameState';
import { useRobotStore } from '@/stores/useRobotStore';
import { useSimulationStore } from '@/stores/useSimulationStore';
import { useTelemetryStore } from '@/stores/useTelemetryStore';
import { useUiStore } from '@/stores/useUiStore';

export type MissionTaskState =
  | 'IDLE'
  | 'PERCEIVING'
  | 'PLANNING'
  | 'EXECUTING'
  | 'VERIFYING'
  | 'SUCCEEDED'
  | 'FAILED'
  | 'STOPPED';

export interface MissionQueueItem {
  id: string;
  rawCommand: string;
  plan: PlannedAction;
  status: 'queued' | 'running' | 'succeeded' | 'failed';
  error?: string;
  recoveryAttempts?: number;
}

interface MissionExecutorState {
  taskState: MissionTaskState;
  currentAction: string;
  progressPct: number;
  failureReason: string | null;
  lastCommand: string | null;
  queue: MissionQueueItem[];
  activeStepElapsedSec: number;
  history: CommandExecutionReport[];

  submitCommand: (rawInput: string) => CommandExecutionReport[];
  retryLastCommand: () => void;
  stopMissionQueue: () => void;
  clearQueue: () => void;
  _setInternal: (patch: Partial<MissionExecutorState>) => void;
}

function dispatchActionImmediate(plan: PlannedAction): void {
  const simState = useSimulationStore.getState();
  const robotState = useRobotStore.getState();

  if (plan.kind === 'stop') {
    useManipulationStore.getState().cancelManipulation(true);
    simState.emergencyStop();
    return;
  }
  if (plan.kind === 'reset') {
    useManipulationStore.getState().cancelManipulation(false);
    simState.resetSimulation();
    robotState.resetToNeutral();
    return;
  }
  if (plan.kind === 'apply_pose' && plan.targetPose) {
    if (simState.emergencyStopped) simState.clearEmergencyStop();
    simState.setClipPlaying(false);
    let nextPose = plan.targetPose;
    if (plan.targetCoordinates && plan.label.startsWith('Look at')) {
      const stLoco = useSteppingStore.getState();
      const localLook = worldToRobotLocal(plan.targetCoordinates, {
        x: stLoco.currentX,
        z: stLoco.currentZ,
        yaw: stLoco.currentYaw,
      });
      const dx = localLook[0];
      const dy = localLook[1] - 1.64;
      const dz = Math.max(0.15, localLook[2] - 0.1);
      nextPose = clampPose({
        ...robotState.targetAngles,
        j_neck_yaw: clampJointAngle('j_neck_yaw', Math.atan2(dx, dz)),
        j_neck_pitch: clampJointAngle('j_neck_pitch', -Math.atan2(dy, dz) * 0.65),
      });
    }
    robotState.setPose(nextPose);
    if (plan.targetCoordinates) {
      robotState.setIkConfig({
        target: plan.targetCoordinates,
        lastErrorMeters: plan.ikErrorMeters ?? 0,
        converged: (plan.ikErrorMeters ?? 0) <= 0.02,
      });
    }
    return;
  }
  if (plan.kind === 'play_clip' && plan.clipId) {
    if (simState.emergencyStopped) simState.clearEmergencyStop();
    if (simState.simulationMode !== 'kinematic') simState.setSimulationMode('kinematic');
    simState.setActiveClip(plan.clipId);
    simState.setPlaybackTime(0);
    simState.setClipPlaying(true);
    return;
  }
  if (plan.kind === 'pick_and_place') {
    useManipulationStore
      .getState()
      .startPickAndPlace(plan.targetObjectId, plan.destinationContainerId, plan.arm);
    return;
  }
  if (plan.kind === 'step_to' && plan.stepTarget) {
    useSteppingStore
      .getState()
      .startStepTo(plan.stepTarget[0], plan.stepTarget[1], plan.label, false, plan.finalYaw ?? 0);
    return;
  }
  if (plan.kind === 'step_relative' && typeof plan.stepDistanceMeters === 'number') {
    useSteppingStore.getState().stepRelative(plan.stepDistanceMeters, plan.label);
    return;
  }
  if (plan.kind === 'turn_by' && typeof plan.turnDeltaRad === 'number') {
    useSteppingStore.getState().turnBy(plan.turnDeltaRad, plan.label);
    return;
  }
  if (plan.kind === 'navigate_astar' && plan.navWaypoints && plan.navWaypoints.length > 0) {
    const stLoco = useSteppingStore.getState();
    const wp = plan.navWaypointId ? NAV_WAYPOINTS[plan.navWaypointId] : undefined;
    if (wp) {
      const obstacles = buildObstacleMap(
        useUiStore.getState().environment,
        getLivePlaygroundObjects(simState.playgroundObjects),
      );
      const replan = planAStarPath({ x: stLoco.currentX, z: stLoco.currentZ }, { x: wp.x, z: wp.z }, obstacles);
      if (replan.success && replan.waypoints.length > 0) {
        stLoco.startPath(replan.waypoints, plan.label, plan.finalYaw ?? wp.yaw);
        return;
      }
    }
    stLoco.startPath(plan.navWaypoints, plan.label, plan.finalYaw ?? null);
  }
}

export const useMissionExecutorStore = create<MissionExecutorState>((set, get) => ({
  taskState: 'IDLE',
  currentAction: 'Standing by for command',
  progressPct: 0,
  failureReason: null,
  lastCommand: null,
  queue: [],
  activeStepElapsedSec: 0,
  history: [],

  _setInternal: (patch) => set((s) => ({ ...s, ...patch })),

  stopMissionQueue: () => {
    useManipulationStore.getState().cancelManipulation(true);
    useSteppingStore.getState().stopStepping(true);
    useSimulationStore.getState().emergencyStop();
    set((s) => ({
      taskState: 'STOPPED',
      currentAction: 'Emergency Stop halted active mission',
      progressPct: 0,
      failureReason: 'Stopped by operator emergency stop.',
      queue: s.queue.map((q) => (q.status === 'running' || q.status === 'queued' ? { ...q, status: 'failed', error: 'Stopped' } : q)),
    }));
  },

  clearQueue: () => set({ queue: [], taskState: 'IDLE', progressPct: 0, currentAction: 'Queue cleared', failureReason: null }),

  retryLastCommand: () => {
    const last = get().lastCommand;
    if (last) {
      get().submitCommand(last);
    }
  },

  submitCommand: (rawInput) => {
    const trimmed = rawInput.trim();
    if (!trimmed) return [];

    const segments = splitMissionCommands(trimmed);
    const robotState = useRobotStore.getState();
    const simState = useSimulationStore.getState();
    const liveObjs = getLivePlaygroundObjects(simState.playgroundObjects);

    const reports: CommandExecutionReport[] = [];
    const newItems: MissionQueueItem[] = [];
    let rollingPose = { ...robotState.targetAngles };

    for (let i = 0; i < segments.length; i++) {
      const seg = segments[i]!;
      const rep = planMissionCommand(seg, rollingPose, liveObjs);
      reports.push(rep);
      if (rep.status === 'executed' && rep.plan) {
        if (rep.plan.targetPose) rollingPose = rep.plan.targetPose;
        newItems.push({
          id: `mq_${Date.now()}_${i}`,
          rawCommand: seg,
          plan: rep.plan,
          status: 'queued',
        });
      }
    }

    const latestFailed = reports.find((r) => r.status !== 'executed');
    if (latestFailed && newItems.length === 0) {
      useTelemetryStore.getState().logEvent('warn', 'MISSION', latestFailed.message);
      set((s) => ({
        taskState: 'FAILED',
        lastCommand: trimmed,
        failureReason: latestFailed.message,
        currentAction: latestFailed.status === 'unsupported' ? 'Unsupported command' : 'Validation rejected',
        progressPct: 0,
        queue: s.queue.filter((q) => q.status === 'succeeded'),
        history: [...reports.reverse(), ...s.history].slice(0, 24),
      }));
      return reports;
    }

    // Immediate E-stop or reset executes deterministically right away
    const urgent = newItems.find((m) => m.plan.kind === 'stop' || m.plan.kind === 'reset');
    if (urgent) {
      dispatchActionImmediate(urgent.plan);
      useTelemetryStore.getState().logEvent('info', 'MISSION', reports[0]?.message ?? urgent.plan.label);
      set((s) => ({
        taskState: urgent.plan.kind === 'stop' ? 'STOPPED' : 'SUCCEEDED',
        currentAction: urgent.plan.label,
        progressPct: urgent.plan.kind === 'stop' ? 0 : 100,
        failureReason: null,
        lastCommand: trimmed,
        queue: [],
        history: [...reports.reverse(), ...s.history].slice(0, 24),
      }));
      return reports;
    }

    // Start first queued step immediately
    const head = newItems[0]!;
    head.status = 'running';
    dispatchActionImmediate(head.plan);
    useTelemetryStore.getState().logEvent('info', 'MISSION', reports.map((r) => r.message).join(' | '));

    set((s) => ({
      taskState: 'EXECUTING',
      currentAction: head.plan.label,
      progressPct: 20,
      failureReason: null,
      lastCommand: trimmed,
      activeStepElapsedSec: 0,
      queue: newItems,
      history: [...reports.reverse(), ...s.history].slice(0, 24),
    }));

    return reports;
  },
}));

let moduleStepElapsedSec = 0;

/**
 * Advances active mission queue state machine in sync with manipulation & clip completion.
 */
export function stepMissionQueueFrame(dt: number): void {
  const st = useMissionExecutorStore.getState();
  if (st.taskState !== 'EXECUTING' && st.taskState !== 'VERIFYING') return;

  const sim = useSimulationStore.getState();
  if (sim.emergencyStopped || liveFrameState.dynamicFallDetected) {
    moduleStepElapsedSec = 0;
    if (liveFrameState.dynamicFallDetected) {
      useSimulationStore.getState().emergencyStop();
      useTelemetryStore.getState().logEvent('error', 'MISSION', 'Fall detected — halted mission via safety E-Stop.');
    }
    st._setInternal({
      taskState: 'STOPPED',
      currentAction: liveFrameState.dynamicFallDetected ? 'Halted by Fall Guard' : 'Halted by E-Stop',
      failureReason: liveFrameState.dynamicFallDetected
        ? 'Robot fall detected during mission execution; reset simulation before resuming.'
        : 'Emergency Stop engaged during execution.',
      progressPct: 0,
    });
    return;
  }

  const runningIdx = st.queue.findIndex((item) => item.status === 'running');
  if (runningIdx < 0) return;

  const currentItem = st.queue[runningIdx]!;
  const elapsed = moduleStepElapsedSec + dt;
  moduleStepElapsedSec = elapsed;

  // Determine step completion / progress
  let stepDone = false;
  let stepFailed: string | null = null;
  let subProgress = Math.min(95, elapsed * 55);

  if (currentItem.plan.kind === 'pick_and_place') {
    const m = useManipulationStore.getState();
    subProgress = m.progressPct;
    if (m.phase === 'succeeded') {
      stepDone = true;
    } else if (m.phase === 'failed' || m.phase === 'stopped') {
      if (m.phase === 'failed' && (currentItem.recoveryAttempts ?? 0) < 1) {
        moduleStepElapsedSec = 0;
        const updated = st.queue.map((item, idx) =>
          idx === runningIdx ? { ...item, recoveryAttempts: (item.recoveryAttempts ?? 0) + 1 } : item,
        );
        useRobotStore.getState().resetToNeutral();
        dispatchActionImmediate(currentItem.plan);
        useTelemetryStore
          .getState()
          .logEvent('warn', 'MISSION', `Recovery triggered for "${currentItem.plan.label}": retrying with fresh scene coordinates.`);
        st._setInternal({
          currentAction: `Recovering & retrying: ${currentItem.plan.label}`,
          queue: updated,
        });
        return;
      }
      stepFailed = m.failureReason ?? 'Manipulation failed verification.';
    }
  } else if (
    currentItem.plan.kind === 'step_to' ||
    currentItem.plan.kind === 'step_relative' ||
    currentItem.plan.kind === 'turn_by' ||
    currentItem.plan.kind === 'navigate_astar'
  ) {
    const stepSt = useSteppingStore.getState();
    if (stepSt.phase === 'settled') {
      stepDone = true;
    } else if (stepSt.phase === 'stopped' || stepSt.phase === 'fallen') {
      stepFailed = stepSt.phase === 'fallen' ? 'Fall detected during locomotion.' : 'Controlled stepping was interrupted.';
    } else {
      subProgress = Math.min(92, elapsed * 25);
    }
  } else if (currentItem.plan.kind === 'play_clip') {
    if (!sim.isClipPlaying && elapsed > 0.2) {
      stepDone = true;
    }
  } else {
    // apply_pose converges cleanly within ~0.9s smooth kinematic transition
    if (elapsed >= 0.95) {
      stepDone = true;
    }
  }

  if (stepFailed) {
    moduleStepElapsedSec = 0;
    const updated = st.queue.map((item, idx) =>
      idx === runningIdx ? { ...item, status: 'failed' as const, error: stepFailed } : item,
    );
    st._setInternal({
      taskState: 'FAILED',
      currentAction: `Failed: ${currentItem.plan.label}`,
      failureReason: stepFailed,
      progressPct: 0,
      queue: updated,
    });
    return;
  }

  if (stepDone) {
    moduleStepElapsedSec = 0;
    const nextIdx = runningIdx + 1;
    if (nextIdx < st.queue.length) {
      const updated = st.queue.map((item, idx) => {
        if (idx === runningIdx) return { ...item, status: 'succeeded' as const };
        if (idx === nextIdx) return { ...item, status: 'running' as const };
        return item;
      });
      const nextItem = updated[nextIdx]!;
      dispatchActionImmediate(nextItem.plan);
      st._setInternal({
        taskState: 'EXECUTING',
        currentAction: nextItem.plan.label,
        progressPct: Math.round((nextIdx / st.queue.length) * 100),
        activeStepElapsedSec: 0,
        queue: updated,
      });
      return;
    } else {
      const updated = st.queue.map((item, idx) =>
        idx === runningIdx ? { ...item, status: 'succeeded' as const } : item,
      );
      st._setInternal({
        taskState: 'SUCCEEDED',
        currentAction: `Completed: ${currentItem.plan.label}`,
        progressPct: 100,
        failureReason: null,
        activeStepElapsedSec: 0,
        queue: updated,
      });
      return;
    }
  }

  const basePct = (runningIdx / Math.max(1, st.queue.length)) * 100;
  const spanPct = 100 / Math.max(1, st.queue.length);
  const nextProgress = Math.round(basePct + (subProgress / 100) * spanPct);
  if (Math.abs(nextProgress - st.progressPct) >= 4) {
    st._setInternal({
      progressPct: nextProgress,
    });
  }
}
