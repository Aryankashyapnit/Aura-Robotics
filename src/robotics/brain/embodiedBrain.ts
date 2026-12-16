import { createNeutralPose } from '@/robotics/joints/jointConfig';
import { worldToRobotLocal } from '@/robotics/kinematics/kinematics';
import { useSteppingStore } from '@/robotics/kinematics/steppingController';
import { buildObstacleMap, type ObstacleBox2D } from '@/robotics/navigation/aStarPlanner';
import { getLivePlaygroundObjects, liveFrameState } from '@/robotics/model/liveFrameState';
import { useMissionExecutorStore } from '@/robotics/mission/missionExecutor';
import { useSimulationStore } from '@/stores/useSimulationStore';
import { useUiStore } from '@/stores/useUiStore';
import type { PlaygroundObject } from '@/types/robotics';

export type RobotSkillId =
  | 'stand_neutral'
  | 'look_at_object'
  | 'reach_target'
  | 'pick_and_place'
  | 'navigate_workstation'
  | 'return_home';

export type BenchmarkMissionId = 'mission_a' | 'mission_b' | 'mission_c';

export interface WorldModelSnapshot {
  timestampMs: number;
  robotPose: { x: number; z: number; yaw: number };
  detectedObjects: Array<{
    id: string;
    name: string;
    position: [number, number, number];
    reachable: boolean;
  }>;
  obstacles: ObstacleBox2D[];
  currentTask: string;
  availableSkills: RobotSkillId[];
  locomotionValidated: boolean;
  manipulationValidated: boolean;
}

export interface BenchmarkSkillStep {
  skill: RobotSkillId;
  command: string;
  preconditionOk: boolean;
  preconditionReason?: string;
}

export function buildWorldModelSnapshot(
  currentTask = 'idle',
  locomotionValidated = true,
  manipulationValidated = true,
): WorldModelSnapshot {
  const sim = useSimulationStore.getState();
  const stLoco = useSteppingStore.getState();
  const env = useUiStore.getState().environment;
  const liveObjs: PlaygroundObject[] = getLivePlaygroundObjects(sim.playgroundObjects);
  const loco = { x: stLoco.currentX, z: stLoco.currentZ, yaw: stLoco.currentYaw };

  const detectedObjects = liveObjs
    .filter((o) => !o.isStatic && (o.type === 'cube' || o.type === 'sphere' || o.type === 'container'))
    .map((o) => {
      const local = worldToRobotLocal(o.position, loco);
      const shoulderX = local[0] >= 0 ? 0.225 : -0.225;
      const dist = Math.hypot(local[0] - shoulderX, local[1] - 1.4, local[2]);
      return {
        id: o.id,
        name: o.name,
        position: [...o.position] as [number, number, number],
        reachable: dist <= 1.05,
      };
    });

  const skills: RobotSkillId[] = ['stand_neutral', 'look_at_object', 'reach_target'];
  if (manipulationValidated) skills.push('pick_and_place');
  if (locomotionValidated) skills.push('navigate_workstation', 'return_home');

  return {
    timestampMs: Date.now(),
    robotPose: loco,
    detectedObjects,
    obstacles: buildObstacleMap(env, liveObjs),
    currentTask,
    availableSkills: skills,
    locomotionValidated,
    manipulationValidated,
  };
}

/**
 * Decomposes Benchmark Missions A, B, or C into validated skill sequences with precondition checks.
 * Mission C is blocked unless both locomotionValidated and manipulationValidated are true.
 */
export function planBenchmarkMission(
  missionId: BenchmarkMissionId,
  world: WorldModelSnapshot,
): { ok: boolean; steps: BenchmarkSkillStep[]; commandString: string; reason?: string } {
  if (liveFrameState.dynamicFallDetected || useSimulationStore.getState().emergencyStopped) {
    return {
      ok: false,
      steps: [],
      commandString: '',
      reason: 'Safety precondition failed: emergency stop or fall state active.',
    };
  }

  if (missionId === 'mission_a') {
    const steps: BenchmarkSkillStep[] = [
      { skill: 'stand_neutral', command: 'Stand upright', preconditionOk: true },
      { skill: 'reach_target', command: 'Reach toward the red cube', preconditionOk: true },
      { skill: 'stand_neutral', command: 'Return to neutral position', preconditionOk: true },
    ];
    return {
      ok: true,
      steps,
      commandString: steps.map((s) => s.command).join(' ; '),
    };
  }

  if (missionId === 'mission_b') {
    if (!world.manipulationValidated) {
      return {
        ok: false,
        steps: [],
        commandString: '',
        reason: 'Mission B blocked: manipulation skill not validated.',
      };
    }
    const steps: BenchmarkSkillStep[] = [
      { skill: 'look_at_object', command: 'Look at the red cube', preconditionOk: true },
      {
        skill: 'pick_and_place',
        command: 'Pick up the red cube and place it in the container',
        preconditionOk: true,
      },
    ];
    return {
      ok: true,
      steps,
      commandString: steps.map((s) => s.command).join(' ; '),
    };
  }

  // Mission C: only enabled when locomotion and manipulation skills are validated
  if (!world.locomotionValidated || !world.manipulationValidated) {
    return {
      ok: false,
      steps: [],
      commandString: '',
      reason: 'Mission C disabled: requires validated locomotion and manipulation skills.',
    };
  }

  const steps: BenchmarkSkillStep[] = [
    { skill: 'navigate_workstation', command: 'Go to workstation one', preconditionOk: true },
    { skill: 'look_at_object', command: 'Look at the red cube', preconditionOk: true },
    {
      skill: 'pick_and_place',
      command: 'Pick up the red cube and place it in the container',
      preconditionOk: true,
    },
    { skill: 'return_home', command: 'Return to the starting position', preconditionOk: true },
  ];
  return {
    ok: true,
    steps,
    commandString: steps.map((s) => s.command).join(' ; '),
  };
}

export function executeBenchmarkMission(
  missionId: BenchmarkMissionId,
  locomotionValidated = true,
  manipulationValidated = true,
): { ok: boolean; reason?: string } {
  const world = buildWorldModelSnapshot(missionId, locomotionValidated, manipulationValidated);
  const plan = planBenchmarkMission(missionId, world);
  if (!plan.ok) {
    return { ok: false, reason: plan.reason };
  }
  useMissionExecutorStore.getState().submitCommand(plan.commandString);
  return { ok: true };
}

export function getNeutralPoseChecksum(): number {
  const pose = createNeutralPose();
  return Object.keys(pose).length;
}
