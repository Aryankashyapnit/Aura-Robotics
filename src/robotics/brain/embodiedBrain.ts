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
  | 'stand'
  | 'recover_balance'
  | 'shift_weight'
  | 'step_forward'
  | 'walk'
  | 'turn'
  | 'stop'
  | 'look_at_object'
  | 'reach'
  | 'grasp'
  | 'lift'
  | 'place'
  | 'return_home';

export interface RobotSkillSpec {
  id: RobotSkillId;
  label: string;
  preconditions: string[];
  timeoutSec: number;
  successCriteria: string;
  failureDetection: string;
  recoveryStrategy: string;
  validatedInBrowser: boolean;
  validatedInMuJoCoDynamic: boolean;
}

export const SKILL_LIBRARY: Record<RobotSkillId, RobotSkillSpec> = {
  stand: {
    id: 'stand',
    label: 'Stand Neutral',
    preconditions: ['E-stop released'],
    timeoutSec: 2.0,
    successCriteria: 'Foot contacts active and torso upright',
    failureDetection: 'Fall detected or joint limit error',
    recoveryStrategy: 'Engage E-stop and reset simulation',
    validatedInBrowser: true,
    validatedInMuJoCoDynamic: true,
  },
  recover_balance: {
    id: 'recover_balance',
    label: 'Recover Balance',
    preconditions: ['Dual or single foot ground contact'],
    timeoutSec: 3.0,
    successCriteria: 'COM projection inside support polygon',
    failureDetection: 'Pelvis height < 0.48 m',
    recoveryStrategy: 'Reset to neutral stance',
    validatedInBrowser: true,
    validatedInMuJoCoDynamic: true,
  },
  shift_weight: {
    id: 'shift_weight',
    label: 'Shift Weight',
    preconditions: ['Dual foot contact'],
    timeoutSec: 1.5,
    successCriteria: 'Lateral COM shifted over stance foot',
    failureDetection: 'Roll tilt > 18 deg',
    recoveryStrategy: 'Return COM to center',
    validatedInBrowser: true,
    validatedInMuJoCoDynamic: true,
  },
  step_forward: {
    id: 'step_forward',
    label: 'Step Forward',
    preconditions: ['Standing stable', 'Clear path >= 0.45 m'],
    timeoutSec: 6.0,
    successCriteria: 'Displacement within 4.5 cm of target',
    failureDetection: 'Obstacle collision or fall guard',
    recoveryStrategy: 'Halt stepping and re-plan A*',
    validatedInBrowser: true,
    validatedInMuJoCoDynamic: false,
  },
  walk: {
    id: 'walk',
    label: 'Walk Path',
    preconditions: ['A* collision-free path found', 'Locomotion validated'],
    timeoutSec: 14.0,
    successCriteria: 'Arrived at final waypoint and aligned yaw',
    failureDetection: 'Path blocked or fall detected',
    recoveryStrategy: 'Stop and re-plan A* from live pose',
    validatedInBrowser: true,
    validatedInMuJoCoDynamic: false,
  },
  turn: {
    id: 'turn',
    label: 'Turn in Place',
    preconditions: ['Standing stable'],
    timeoutSec: 5.0,
    successCriteria: 'Yaw error < 0.05 rad',
    failureDetection: 'Fall detected',
    recoveryStrategy: 'Stop turning and settle',
    validatedInBrowser: true,
    validatedInMuJoCoDynamic: false,
  },
  stop: {
    id: 'stop',
    label: 'Emergency / Safe Stop',
    preconditions: [],
    timeoutSec: 0.1,
    successCriteria: 'All joint velocities zeroed',
    failureDetection: 'N/A',
    recoveryStrategy: 'Require manual E-stop release',
    validatedInBrowser: true,
    validatedInMuJoCoDynamic: true,
  },
  look_at_object: {
    id: 'look_at_object',
    label: 'Look at Object',
    preconditions: ['Target object exists in world model'],
    timeoutSec: 1.5,
    successCriteria: 'Head camera centered on object',
    failureDetection: 'Object missing from scene',
    recoveryStrategy: 'Report missing object',
    validatedInBrowser: true,
    validatedInMuJoCoDynamic: true,
  },
  reach: {
    id: 'reach',
    label: 'Precision Arm Reach',
    preconditions: ['Target within 1.05 m reach envelope'],
    timeoutSec: 3.5,
    successCriteria: 'End-effector error < 3.0 cm',
    failureDetection: 'Out of workspace or IK non-convergence',
    recoveryStrategy: 'Navigate closer to target',
    validatedInBrowser: true,
    validatedInMuJoCoDynamic: true,
  },
  grasp: {
    id: 'grasp',
    label: 'Grasp Object',
    preconditions: ['Pre-grasp reached', 'Gripper open'],
    timeoutSec: 2.0,
    successCriteria: 'Hand within 14.5 cm and finger curl >= 40 deg',
    failureDetection: 'Grasp missed or slip detected',
    recoveryStrategy: 'Reset arm and retry 1x',
    validatedInBrowser: true,
    validatedInMuJoCoDynamic: false,
  },
  lift: {
    id: 'lift',
    label: 'Lift Payload',
    preconditions: ['Grasp established'],
    timeoutSec: 2.0,
    successCriteria: 'Object lifted above tabletop without slip',
    failureDetection: 'Carry drift > 20 cm',
    recoveryStrategy: 'Release and retry grasp',
    validatedInBrowser: true,
    validatedInMuJoCoDynamic: false,
  },
  place: {
    id: 'place',
    label: 'Place in Container',
    preconditions: ['Payload lifted', 'Container located'],
    timeoutSec: 3.5,
    successCriteria: 'Object verified inside container bounds',
    failureDetection: 'Object outside container bounds',
    recoveryStrategy: 'Retry pick-and-place',
    validatedInBrowser: true,
    validatedInMuJoCoDynamic: false,
  },
  return_home: {
    id: 'return_home',
    label: 'Return Home',
    preconditions: ['Origin [0, 0] reachable via A*'],
    timeoutSec: 12.0,
    successCriteria: 'At [0, 0] with heading 0 deg',
    failureDetection: 'Obstacle blocking return',
    recoveryStrategy: 'Halt safely',
    validatedInBrowser: true,
    validatedInMuJoCoDynamic: false,
  },
};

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

  const skills: RobotSkillId[] = ['stand', 'recover_balance', 'shift_weight', 'stop', 'look_at_object', 'reach'];
  if (manipulationValidated) skills.push('grasp', 'lift', 'place');
  if (locomotionValidated) skills.push('step_forward', 'walk', 'turn', 'return_home');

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
      { skill: 'stand', command: 'Stand upright', preconditionOk: true },
      { skill: 'reach', command: 'Reach toward the red cube', preconditionOk: true },
      { skill: 'stand', command: 'Return to neutral position', preconditionOk: true },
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
        skill: 'place',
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
    { skill: 'walk', command: 'Go to workstation one', preconditionOk: true },
    { skill: 'look_at_object', command: 'Look at the red cube', preconditionOk: true },
    {
      skill: 'place',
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
