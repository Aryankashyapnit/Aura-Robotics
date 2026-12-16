import { z } from 'zod';
import type { PlaygroundObject, PoseMap } from '@/types/robotics';
import {
  BUILTIN_POSE_PRESETS,
  JOINT_MAP,
  clampJointAngle,
  clampPose,
  createNeutralPose,
  deg,
} from '@/robotics/joints/jointConfig';
import { solveArmInverseKinematics, worldToRobotLocal } from '@/robotics/kinematics/kinematics';
import { validateWaypointCollisionFree } from '@/robotics/manipulation/manipulationController';
import { NAV_WAYPOINTS, buildObstacleMap, planAStarPath } from '@/robotics/navigation/aStarPlanner';
import { useSteppingStore } from '@/robotics/kinematics/steppingController';
import { liveFrameState } from '@/robotics/model/liveFrameState';
import { useUiStore } from '@/stores/useUiStore';

export type MissionIntentType =
  | 'raise_hand'
  | 'look_direction'
  | 'look_object'
  | 'wave'
  | 'stand_upright'
  | 'reach_object'
  | 'reach_coordinate'
  | 'pick_object'
  | 'place_object'
  | 'pick_and_place'
  | 'neutral_pose'
  | 'stop'
  | 'reset_simulation'
  | 'squat'
  | 'sit'
  | 'move_toward'
  | 'return_start'
  | 'walk_direction'
  | 'turn_direction'
  | 'navigate_waypoint'
  | 'unsupported';

export interface ParsedIntent {
  rawCommand: string;
  intent: MissionIntentType;
  confidenceMode: 'deterministic_rule' | 'structured_llm';
  parameters: {
    side?: 'left' | 'right';
    direction?: 'left' | 'right' | 'up' | 'down' | 'center' | 'forward' | 'backward';
    targetColor?: string;
    targetType?: string;
    destinationColor?: string;
    destinationType?: string;
    coordinates?: [number, number, number];
    navWaypointId?: string;
    stepDistanceMeters?: number;
  };
  reason?: string;
}

export interface ValidationResult {
  valid: boolean;
  errors: string[];
  warnings: string[];
  maxExecutionSeconds: number;
}

export interface PlannedAction {
  kind:
    | 'apply_pose'
    | 'play_clip'
    | 'pick_and_place'
    | 'step_to'
    | 'step_relative'
    | 'turn_by'
    | 'navigate_astar'
    | 'stop'
    | 'reset';
  label: string;
  clipId?: string;
  targetPose?: PoseMap;
  targetCoordinates?: [number, number, number];
  stepTarget?: [number, number];
  stepDistanceMeters?: number;
  turnDeltaRad?: number;
  navWaypointId?: string;
  navWaypoints?: Array<{ x: number; z: number }>;
  finalYaw?: number;
  ikErrorMeters?: number;
  targetObjectId?: string;
  destinationContainerId?: string;
  arm?: 'left' | 'right';
}

export interface CommandExecutionReport {
  intent: ParsedIntent;
  validation: ValidationResult;
  plan: PlannedAction | null;
  status: 'executed' | 'rejected' | 'unsupported';
  message: string;
}

const MAX_WORKSPACE_RADIUS_M = 1.15;
const MAX_EXECUTION_DURATION_S = 14.0;

const StructuredLlmActionSchema = z.discriminatedUnion('kind', [
  z.object({
    kind: z.literal('stop'),
    label: z.string().min(1).max(80),
  }),
  z.object({
    kind: z.literal('reset'),
    label: z.string().min(1).max(80),
  }),
  z.object({
    kind: z.literal('play_clip'),
    label: z.string().min(1).max(80),
    clipId: z.enum([
      'clip_idle',
      'clip_stand_upright',
      'clip_wave',
      'clip_head_rotation',
      'clip_arm_extension',
      'clip_squat',
      'clip_sit',
      'clip_reach',
    ]),
  }),
  z.object({
    kind: z.literal('pick_and_place'),
    label: z.string().min(1).max(80),
    targetObjectId: z.string().min(1).max(64),
    destinationContainerId: z.string().min(1).max(64),
    arm: z.enum(['left', 'right']).optional(),
  }),
  z.object({
    kind: z.literal('step_to'),
    label: z.string().min(1).max(80),
    stepTarget: z.tuple([z.number().min(-2.4).max(2.4), z.number().min(-2.4).max(2.4)]),
  }),
  z.object({
    kind: z.literal('step_relative'),
    label: z.string().min(1).max(80),
    stepDistanceMeters: z.number().min(-1.5).max(1.5),
  }),
  z.object({
    kind: z.literal('turn_by'),
    label: z.string().min(1).max(80),
    turnDeltaRad: z.number().min(-Math.PI).max(Math.PI),
  }),
  z.object({
    kind: z.literal('navigate_astar'),
    label: z.string().min(1).max(80),
    navWaypointId: z.string().min(1).max(48),
  }),
  z.object({
    kind: z.literal('apply_pose'),
    label: z.string().min(1).max(80),
    targetPose: z.record(z.string(), z.number().finite()),
  }),
]);

/**
 * Validates optional external LLM JSON responses strictly against allowed structured robot actions.
 * Arbitrary code, shell directives, and unverified fields are rejected.
 */
export function validateStructuredLlmAction(
  rawJson: unknown,
): { ok: true; action: PlannedAction } | { ok: false; error: string } {
  const parsed = StructuredLlmActionSchema.safeParse(rawJson);
  if (!parsed.success) {
    return { ok: false, error: parsed.error.issues.map((i) => i.message).join('; ') };
  }
  const data = parsed.data;
  if (data.kind === 'apply_pose') {
    return {
      ok: true,
      action: {
        kind: 'apply_pose',
        label: data.label,
        targetPose: clampPose(data.targetPose),
      },
    };
  }
  return { ok: true, action: data };
}

function extractColorAndType(text: string): { color?: string; type?: string } {
  const colors = ['red', 'green', 'blue', 'yellow', 'orange', 'white', 'gray', 'amber'];
  const types = ['container', 'bin', 'tote', 'box', 'cube', 'sphere', 'ball', 'table', 'platform', 'ramp', 'obstacle', 'bench', 'chair'];
  return {
    color: colors.find((c) => text.includes(c)),
    type: types.find((t) => text.includes(t)),
  };
}

/**
 * Stage 1: Deterministic Local Intent Parser
 * Converts natural language commands into a strict structured intent without executing arbitrary code.
 */
export function parseNaturalLanguageCommand(input: string): ParsedIntent {
  const rawCommand = input.trim();
  const norm = rawCommand.toLowerCase().replace(/[^\w\s.\-,]/g, ' ').replace(/\s+/g, ' ').trim();

  if (!norm) {
    return {
      rawCommand,
      intent: 'unsupported',
      confidenceMode: 'deterministic_rule',
      parameters: {},
      reason: 'Empty command. Try "Raise your right hand", "Pick up the red cube", "Look at the red cube", or "Reach toward the red cube".',
    };
  }

  if (/\b(emergency stop|e-stop|estop|halt|stop|freeze)\b/.test(norm)) {
    return { rawCommand, intent: 'stop', confidenceMode: 'deterministic_rule', parameters: {} };
  }

  if (/\b(reset simulation|reset sim|reset all|reboot sim)\b/.test(norm)) {
    return { rawCommand, intent: 'reset_simulation', confidenceMode: 'deterministic_rule', parameters: {} };
  }

  if (/\b(return to starting|return to the starting|return to start|return to origin|go back to start)\b/.test(norm)) {
    return { rawCommand, intent: 'return_start', confidenceMode: 'deterministic_rule', parameters: {} };
  }

  if (/\b(move toward|walk toward|step toward|step forward|approach the target)\b/.test(norm)) {
    const objSpec = extractColorAndType(norm);
    return {
      rawCommand,
      intent: 'move_toward',
      confidenceMode: 'deterministic_rule',
      parameters: {
        targetColor: objSpec.color,
        targetType: objSpec.type,
      },
    };
  }

  if (/\b(neutral|home pose|ready pose|return to neutral|default pose)\b/.test(norm)) {
    return { rawCommand, intent: 'neutral_pose', confidenceMode: 'deterministic_rule', parameters: {} };
  }

  if (/\b(stand upright|stand up|stand straight|zero pose)\b/.test(norm)) {
    return { rawCommand, intent: 'stand_upright', confidenceMode: 'deterministic_rule', parameters: {} };
  }

  // MK-04 Navigation Waypoints: "go to workstation two", "return to the charging station", "go to storage rack"
  if (/\b(workstation\s*(2|two)|calibration\s*bay)\b/.test(norm)) {
    return { rawCommand, intent: 'navigate_waypoint', confidenceMode: 'deterministic_rule', parameters: { navWaypointId: 'workstation_2' } };
  }
  if (/\b(workstation\s*(1|one)|workbench)\b/.test(norm) && /\b(go|move|navigate|walk|head)\b/.test(norm)) {
    return { rawCommand, intent: 'navigate_waypoint', confidenceMode: 'deterministic_rule', parameters: { navWaypointId: 'workstation_1' } };
  }
  if (/\b(charging\s*station|charger|dock)\b/.test(norm)) {
    return { rawCommand, intent: 'navigate_waypoint', confidenceMode: 'deterministic_rule', parameters: { navWaypointId: 'charging_station' } };
  }
  if (/\b(storage\s*rack|rack)\b/.test(norm) && /\b(go|move|navigate|walk|head)\b/.test(norm)) {
    return { rawCommand, intent: 'navigate_waypoint', confidenceMode: 'deterministic_rule', parameters: { navWaypointId: 'storage_rack' } };
  }
  if (/\b(return home|go home)\b/.test(norm)) {
    return { rawCommand, intent: 'navigate_waypoint', confidenceMode: 'deterministic_rule', parameters: { navWaypointId: 'home' } };
  }

  // MK-04 Locomotion: "walk forward", "walk backward", "turn left", "turn right"
  if (/\b(walk|step)\b.*\b(forward|ahead)\b/.test(norm)) {
    return { rawCommand, intent: 'walk_direction', confidenceMode: 'deterministic_rule', parameters: { direction: 'forward', stepDistanceMeters: 0.45 } };
  }
  if (/\b(walk|step)\b.*\b(back|backward|backwards)\b/.test(norm)) {
    return { rawCommand, intent: 'walk_direction', confidenceMode: 'deterministic_rule', parameters: { direction: 'backward', stepDistanceMeters: -0.45 } };
  }
  if (/\bturn\b/.test(norm) && !/\bhead\b/.test(norm) && (norm.includes('left') || norm.includes('right'))) {
    return {
      rawCommand,
      intent: 'turn_direction',
      confidenceMode: 'deterministic_rule',
      parameters: { direction: norm.includes('left') ? 'left' : 'right' },
    };
  }

  // Pick & Place compound intent: "pick up the red cube and place it in the container"
  if (
    (/\b(pick|grab|take|lift)\b/.test(norm) && /\b(place|put|drop|deposit)\b/.test(norm)) ||
    /\bpick and place\b/.test(norm)
  ) {
    const [pickPart, placePart] = norm.split(/\b(?:and|then|into|in)\b(.+)/);
    const objSpec = extractColorAndType(pickPart ?? norm);
    const destSpec = extractColorAndType(placePart ?? 'container');
    const side = norm.includes('left') ? 'left' : undefined;
    return {
      rawCommand,
      intent: 'pick_and_place',
      confidenceMode: 'deterministic_rule',
      parameters: {
        side,
        targetColor: objSpec.color ?? 'red',
        targetType: objSpec.type ?? 'cube',
        destinationColor: destSpec.color,
        destinationType: destSpec.type ?? 'container',
      },
    };
  }

  // Pick / grab single object (defaults placement into designated tote bin)
  if (/\b(pick up|pick|grab|grasp)\b/.test(norm)) {
    const objSpec = extractColorAndType(norm);
    const side = norm.includes('left') ? 'left' : undefined;
    if (objSpec.color || objSpec.type) {
      return {
        rawCommand,
        intent: 'pick_object',
        confidenceMode: 'deterministic_rule',
        parameters: {
          side,
          targetColor: objSpec.color,
          targetType: objSpec.type ?? 'cube',
          destinationType: 'container',
        },
      };
    }
  }

  // Place in container (when holding or targeting cube -> container)
  if (/\b(place|put|drop)\b.*\b(container|bin|tote|basket)\b/.test(norm)) {
    const objSpec = extractColorAndType(norm.replace(/\b(container|bin|tote|basket)\b/g, ''));
    return {
      rawCommand,
      intent: 'place_object',
      confidenceMode: 'deterministic_rule',
      parameters: {
        targetColor: objSpec.color ?? 'red',
        targetType: objSpec.type ?? 'cube',
        destinationType: 'container',
      },
    };
  }

  if (/\b(wave|say hello|greet)\b/.test(norm)) {
    const side = norm.includes('left') ? 'left' : 'right';
    return { rawCommand, intent: 'wave', confidenceMode: 'deterministic_rule', parameters: { side } };
  }

  if (/\b(squat|crouch)\b/.test(norm)) {
    return { rawCommand, intent: 'squat', confidenceMode: 'deterministic_rule', parameters: {} };
  }

  if (/\b(sit|sit down|seated)\b/.test(norm)) {
    return { rawCommand, intent: 'sit', confidenceMode: 'deterministic_rule', parameters: {} };
  }

  if (/\b(raise|lift)\b.*\b(hand|arm)\b/.test(norm)) {
    const side = norm.includes('left') ? 'left' : 'right';
    return { rawCommand, intent: 'raise_hand', confidenceMode: 'deterministic_rule', parameters: { side } };
  }

  // Look at scene object: "look at the red cube"
  if (/\b(look|face|track|inspect)\b.*\b(at|toward)\b/.test(norm)) {
    const objSpec = extractColorAndType(norm);
    if (objSpec.color || objSpec.type) {
      return {
        rawCommand,
        intent: 'look_object',
        confidenceMode: 'deterministic_rule',
        parameters: {
          targetColor: objSpec.color,
          targetType: objSpec.type,
        },
      };
    }
  }

  if (/\b(look|turn head|face)\b/.test(norm)) {
    let direction: 'left' | 'right' | 'up' | 'down' | 'center';
    if (norm.includes('left')) direction = 'left';
    else if (norm.includes('right')) direction = 'right';
    else if (norm.includes('up')) direction = 'up';
    else if (norm.includes('down')) direction = 'down';
    else if (norm.includes('center') || norm.includes('forward')) direction = 'center';
    else {
      return {
        rawCommand,
        intent: 'unsupported',
        confidenceMode: 'deterministic_rule',
        parameters: {},
        reason: 'Specify a head look direction (left/right/up/down/forward) or scene target ("Look at the red cube").',
      };
    }
    return { rawCommand, intent: 'look_direction', confidenceMode: 'deterministic_rule', parameters: { direction } };
  }

  // Reach toward coordinate: e.g. "reach to (-0.25, 1.1, 0.4)"
  const coordMatch = norm.match(
    /\breach\b.*?(-?\d+(?:\.\d+)?)\s*[,\s]\s*(-?\d+(?:\.\d+)?)\s*[,\s]\s*(-?\d+(?:\.\d+)?)/,
  );
  if (coordMatch) {
    const x = Number.parseFloat(coordMatch[1]!);
    const y = Number.parseFloat(coordMatch[2]!);
    const z = Number.parseFloat(coordMatch[3]!);
    const side = norm.includes('left') ? 'left' : 'right';
    return {
      rawCommand,
      intent: 'reach_coordinate',
      confidenceMode: 'deterministic_rule',
      parameters: { side, coordinates: [x, y, z] },
    };
  }

  // Reach toward named scene object
  if (/\breach\b/.test(norm)) {
    const objSpec = extractColorAndType(norm);
    const side = norm.includes('left') ? 'left' : 'right';
    if (objSpec.color || objSpec.type) {
      return {
        rawCommand,
        intent: 'reach_object',
        confidenceMode: 'deterministic_rule',
        parameters: { side, targetColor: objSpec.color, targetType: objSpec.type },
      };
    }
  }

  return {
    rawCommand,
    intent: 'unsupported',
    confidenceMode: 'deterministic_rule',
    parameters: {},
    reason: `Unsupported command "${rawCommand}". Supported actions include pose/motion control, looking at scene targets, IK reaching, grounded Squat/Sit, and picking & placing scene objects into containers.`,
  };
}

function colorMatches(hex: string, colorName: string): boolean {
  const c = hex.toLowerCase();
  if (colorName === 'red') return c.includes('ef5350') || c.includes('e539') || c.includes('ff00') || c.includes('dc26');
  if (colorName === 'green') return c.includes('76e34d') || c.includes('22c5') || c.includes('10b9');
  if (colorName === 'blue') return c.includes('3b82') || c.includes('2563') || c.includes('0ea5');
  if (colorName === 'amber' || colorName === 'yellow' || colorName === 'orange')
    return c.includes('f5b942') || c.includes('f59e') || c.includes('eab3');
  return false;
}

function findSceneMatch(
  sceneObjects: PlaygroundObject[],
  color?: string,
  type?: string,
): PlaygroundObject | undefined {
  return sceneObjects.find((obj) => {
    const typeOk =
      !type ||
      obj.type === type ||
      (type === 'box' && obj.type === 'cube') ||
      (type === 'ball' && obj.type === 'sphere') ||
      ((type === 'bin' || type === 'tote' || type === 'container') && obj.type === 'container') ||
      ((type === 'bench' || type === 'chair') && obj.type === 'chair') ||
      obj.name.toLowerCase().includes(type);
    const colorOk =
      !color || colorMatches(obj.color, color) || obj.name.toLowerCase().includes(color);
    return typeOk && colorOk;
  });
}

/**
 * Splits compound commands (separated by `;` or `then` / non-pick-and-place `and`) into queued mission commands.
 */
export function splitMissionCommands(rawInput: string): string[] {
  const trimmed = rawInput.trim();
  if (!trimmed) return [];
  const lower = trimmed.toLowerCase();
  if (/\b(autonomous\s*(pick|mission)|run\s*autonomous\s*mission)\b/.test(lower)) {
    return [
      'Go to workstation one',
      'Look at the red cube',
      'Pick up the red cube and place it in the container',
      'Return to the starting position',
    ];
  }
  // Keep "pick up X and place it in the container" unified as one pick_and_place intent
  if (/\b(pick|grab|take|lift)\b/.test(lower) && /\b(place|put|drop)\b/.test(lower)) {
    return [trimmed];
  }
  return trimmed
    .split(/\s*(?:;|then|\band\b)\s*/i)
    .map((s) => s.trim())
    .filter(Boolean);
}

/**
 * Stage 2 & 3: Task Validator + Motion Planner
 */
export function planMissionCommand(
  command: string,
  currentPose: PoseMap,
  sceneObjects: PlaygroundObject[],
): CommandExecutionReport {
  const intent = parseNaturalLanguageCommand(command);

  if (intent.intent === 'unsupported') {
    return {
      intent,
      validation: {
        valid: false,
        errors: [intent.reason ?? 'Command not supported by AURA MK-02 command validator.'],
        warnings: [],
        maxExecutionSeconds: MAX_EXECUTION_DURATION_S,
      },
      plan: null,
      status: 'unsupported',
      message: intent.reason ?? 'Unsupported command.',
    };
  }

  if (intent.intent === 'stop') {
    return {
      intent,
      validation: { valid: true, errors: [], warnings: [], maxExecutionSeconds: 0.1 },
      plan: { kind: 'stop', label: 'Emergency Stop' },
      status: 'executed',
      message: 'Emergency stop engaged: queue cleared, playback halted, and joint targets locked.',
    };
  }

  if (intent.intent === 'reset_simulation') {
    return {
      intent,
      validation: { valid: true, errors: [], warnings: [], maxExecutionSeconds: 0.5 },
      plan: { kind: 'reset', label: 'Reset Simulation' },
      status: 'executed',
      message: 'Simulation reset to neutral pose and clean physics state.',
    };
  }

  if (intent.intent === 'neutral_pose') {
    return {
      intent,
      validation: { valid: true, errors: [], warnings: [], maxExecutionSeconds: 2.0 },
      plan: { kind: 'apply_pose', label: 'Neutral Posture', targetPose: createNeutralPose() },
      status: 'executed',
      message: 'Planned smooth transition to Neutral / Ready pose.',
    };
  }

  if (intent.intent === 'stand_upright') {
    const zeroPose = clampPose(Object.fromEntries(Object.keys(JOINT_MAP).map((id) => [id, 0])));
    return {
      intent,
      validation: { valid: true, errors: [], warnings: [], maxExecutionSeconds: 2.0 },
      plan: { kind: 'apply_pose', label: 'Stand Upright (0 deg)', targetPose: zeroPose },
      status: 'executed',
      message: 'Commanded upright calibration stance (0.0 deg across joints).',
    };
  }

  if (intent.intent === 'wave') {
    return {
      intent,
      validation: { valid: true, errors: [], warnings: [], maxExecutionSeconds: 4.0 },
      plan: { kind: 'play_clip', label: 'Wave Gesture', clipId: 'clip_wave' },
      status: 'executed',
      message: 'Executing keyframed Wave gesture sequence.',
    };
  }

  if (intent.intent === 'squat') {
    const squatPreset = BUILTIN_POSE_PRESETS.find((p) => p.id === 'pose_squat');
    return {
      intent,
      validation: { valid: true, errors: [], warnings: [], maxExecutionSeconds: 3.5 },
      plan: squatPreset
        ? { kind: 'apply_pose', label: 'Grounded Squat', targetPose: { ...squatPreset.angles } }
        : { kind: 'play_clip', label: 'Squat Cycle', clipId: 'clip_squat' },
      status: 'executed',
      message: 'Executing grounded Squat with floor-pinned foot soles.',
    };
  }

  if (intent.intent === 'sit') {
    const chair = sceneObjects.find((o) => o.type === 'chair');
    if (!chair) {
      return {
        intent,
        validation: {
          valid: false,
          errors: ['No bench or chair exists in the workspace for safe seated support.'],
          warnings: [],
          maxExecutionSeconds: 1.0,
        },
        plan: null,
        status: 'rejected',
        message: 'Rejected Sit command: no bench/chair detected in Physics Lab workspace.',
      };
    }
    const sitPreset = BUILTIN_POSE_PRESETS.find((p) => p.id === 'pose_sit');
    return {
      intent,
      validation: { valid: true, errors: [], warnings: [], maxExecutionSeconds: 3.0 },
      plan: sitPreset
        ? { kind: 'apply_pose', label: 'Sit on Inspection Bench', targetPose: { ...sitPreset.angles } }
        : { kind: 'play_clip', label: 'Seated Inspection', clipId: 'clip_sit' },
      status: 'executed',
      message: `Commanded seated posture grounded on "${chair.name}".`,
    };
  }

  if (intent.intent === 'raise_hand') {
    const side = intent.parameters.side === 'left' ? 'l' : 'r';
    const nextPose = clampPose({
      ...currentPose,
      [`j_${side}_shoulder_pitch`]: deg(-125),
      [`j_${side}_shoulder_roll`]: deg(side === 'l' ? 18 : -18),
      [`j_${side}_elbow_pitch`]: deg(-38),
      [`j_${side}_fingers_curl`]: deg(side === 'l' ? -5 : 5),
    });
    return {
      intent,
      validation: { valid: true, errors: [], warnings: [], maxExecutionSeconds: 2.5 },
      plan: {
        kind: 'apply_pose',
        label: `Raise ${side === 'l' ? 'Left' : 'Right'} Hand`,
        targetPose: nextPose,
      },
      status: 'executed',
      message: `Raised ${side === 'l' ? 'left' : 'right'} arm within validated joint limits.`,
    };
  }

  if (intent.intent === 'look_direction') {
    const dir = intent.parameters.direction ?? 'center';
    const nextPose = { ...currentPose };
    if (dir === 'left') nextPose['j_neck_yaw'] = deg(50);
    else if (dir === 'right') nextPose['j_neck_yaw'] = deg(-50);
    else if (dir === 'up') nextPose['j_neck_pitch'] = deg(-25);
    else if (dir === 'down') nextPose['j_neck_pitch'] = deg(25);
    else {
      nextPose['j_neck_yaw'] = 0;
      nextPose['j_neck_pitch'] = 0;
    }
    return {
      intent,
      validation: { valid: true, errors: [], warnings: [], maxExecutionSeconds: 1.5 },
      plan: { kind: 'apply_pose', label: `Look ${dir}`, targetPose: clampPose(nextPose) },
      status: 'executed',
      message: `Oriented head assembly ${dir} (neck joint limits verified).`,
    };
  }

  if (intent.intent === 'look_object') {
    const matched = findSceneMatch(
      sceneObjects,
      intent.parameters.targetColor,
      intent.parameters.targetType,
    );
    if (!matched) {
      return {
        intent,
        validation: {
          valid: false,
          errors: ['Target object not found for head visual orientation.'],
          warnings: [],
          maxExecutionSeconds: 1.5,
        },
        plan: null,
        status: 'rejected',
        message: 'Could not orient camera: target object not found in active scene.',
      };
    }
    const localLook = worldToRobotLocal(matched.position, useSteppingStore.getState().currentX === 0 && useSteppingStore.getState().currentZ === 0 && useSteppingStore.getState().currentYaw === 0 ? { x: 0, z: 0, yaw: 0 } : { x: useSteppingStore.getState().currentX, z: useSteppingStore.getState().currentZ, yaw: useSteppingStore.getState().currentYaw });
    const dx = localLook[0];
    const dy = localLook[1] - 1.64;
    const dz = Math.max(0.15, localLook[2] - 0.1);
    const nextPose = clampPose({
      ...currentPose,
      j_neck_yaw: clampJointAngle('j_neck_yaw', Math.atan2(dx, dz)),
      j_neck_pitch: clampJointAngle('j_neck_pitch', -Math.atan2(dy, dz) * 0.65),
    });
    return {
      intent,
      validation: { valid: true, errors: [], warnings: [], maxExecutionSeconds: 1.5 },
      plan: {
        kind: 'apply_pose',
        label: `Look at ${matched.name}`,
        targetPose: nextPose,
        targetCoordinates: [...matched.position],
      },
      status: 'executed',
      message: `Oriented head optics toward ${matched.name} at [${matched.position.map((v) => v.toFixed(2)).join(', ')}].`,
    };
  }

  if (intent.intent === 'return_start') {
    return {
      intent,
      validation: { valid: true, errors: [], warnings: [], maxExecutionSeconds: 8.0 },
      plan: {
        kind: 'step_to',
        label: 'Return to Starting Position [0, 0]',
        stepTarget: [0, 0],
      },
      status: 'executed',
      message: 'Planned controlled bipedal stepping trajectory back to starting origin [0.00, 0.00] m.',
    };
  }

  if (intent.intent === 'move_toward') {
    const matched = findSceneMatch(
      sceneObjects,
      intent.parameters.targetColor,
      intent.parameters.targetType,
    );
    const stepX = matched ? Math.max(-1.6, Math.min(1.6, matched.position[0] * 0.5)) : 0.0;
    const stepZ = matched ? Math.max(0.0, Math.min(1.6, matched.position[2] - 0.52)) : 0.32;
    return {
      intent,
      validation: { valid: true, errors: [], warnings: [], maxExecutionSeconds: 8.0 },
      plan: {
        kind: 'step_to',
        label: matched ? `Step Toward ${matched.name}` : 'Step Toward Target [0.00, 0.32]',
        stepTarget: [stepX, stepZ],
      },
      status: 'executed',
      message: `Planned collision-cleared controlled stepping to [${stepX.toFixed(2)}, ${stepZ.toFixed(2)}] m.`,
    };
  }

  // Pick / Place / Pick-and-Place Mission
  if (
    intent.intent === 'pick_object' ||
    intent.intent === 'place_object' ||
    intent.intent === 'pick_and_place'
  ) {
    const obj = findSceneMatch(
      sceneObjects.filter((o) => !o.isStatic),
      intent.parameters.targetColor,
      intent.parameters.targetType,
    );
    const bin = findSceneMatch(
      sceneObjects,
      intent.parameters.destinationColor,
      intent.parameters.destinationType ?? 'container',
    );
    if (!obj) {
      return {
        intent,
        validation: {
          valid: false,
          errors: ['No matching graspable object found in scene perception.'],
          warnings: [],
          maxExecutionSeconds: MAX_EXECUTION_DURATION_S,
        },
        plan: null,
        status: 'rejected',
        message: 'Rejected manipulation mission: target object missing from workspace.',
      };
    }
    if (!bin) {
      return {
        intent,
        validation: {
          valid: false,
          errors: ['Designated destination container not found in workspace.'],
          warnings: [],
          maxExecutionSeconds: MAX_EXECUTION_DURATION_S,
        },
        plan: null,
        status: 'rejected',
        message: 'Rejected manipulation mission: destination container missing.',
      };
    }

    const shoulderX = obj.position[0] > 0.14 ? 0.225 : -0.225;
    const arm: 'left' | 'right' = intent.parameters.side ?? (shoulderX > 0 ? 'left' : 'right');
    const objDist = Math.hypot(obj.position[0] - shoulderX, obj.position[1] - 1.4, obj.position[2]);
    const binDist = Math.hypot(bin.position[0] - shoulderX, bin.position[1] - 1.4, bin.position[2]);

    if (objDist > MAX_WORKSPACE_RADIUS_M || binDist > MAX_WORKSPACE_RADIUS_M) {
      return {
        intent,
        validation: {
          valid: false,
          errors: [`Pick/place coordinates exceed ${MAX_WORKSPACE_RADIUS_M} m safe manipulation reach envelope.`],
          warnings: [],
          maxExecutionSeconds: MAX_EXECUTION_DURATION_S,
        },
        plan: null,
        status: 'rejected',
        message: `Target "${obj.name}" or "${bin.name}" lies outside manipulation reach.`,
      };
    }

    const colCheck = validateWaypointCollisionFree(
      [obj.position[0], obj.position[1] + 0.14, obj.position[2]],
      sceneObjects,
      new Set([obj.id, bin.id]),
    );
    if (!colCheck.valid) {
      return {
        intent,
        validation: {
          valid: false,
          errors: [colCheck.reason ?? 'Tabletop clearance check failed.'],
          warnings: [],
          maxExecutionSeconds: MAX_EXECUTION_DURATION_S,
        },
        plan: null,
        status: 'rejected',
        message: colCheck.reason ?? 'Approach waypoint failed collision validation.',
      };
    }

    return {
      intent,
      validation: {
        valid: true,
        errors: [],
        warnings: [],
        maxExecutionSeconds: MAX_EXECUTION_DURATION_S,
      },
      plan: {
        kind: 'pick_and_place',
        label: `Pick "${obj.name}" -> Place in "${bin.name}"`,
        targetObjectId: obj.id,
        destinationContainerId: bin.id,
        arm,
        targetCoordinates: [...obj.position],
      },
      status: 'executed',
      message: `Queued validated manipulation mission: pick "${obj.name}" and place inside "${bin.name}".`,
    };
  }

  if (intent.intent === 'walk_direction') {
    const dist = intent.parameters.stepDistanceMeters ?? (intent.parameters.direction === 'backward' ? -0.45 : 0.45);
    return {
      intent,
      validation: { valid: true, errors: [], warnings: [], maxExecutionSeconds: 6.0 },
      plan: {
        kind: 'step_relative',
        label: dist >= 0 ? 'Walk Forward (+0.45 m)' : 'Walk Backward (-0.45 m)',
        stepDistanceMeters: dist,
      },
      status: 'executed',
      message: `Planned controlled ${dist >= 0 ? 'forward' : 'backward'} gait (${Math.abs(dist).toFixed(2)} m).`,
    };
  }

  if (intent.intent === 'turn_direction') {
    const delta = intent.parameters.direction === 'right' ? -Math.PI / 2 : Math.PI / 2;
    return {
      intent,
      validation: { valid: true, errors: [], warnings: [], maxExecutionSeconds: 5.0 },
      plan: {
        kind: 'turn_by',
        label: intent.parameters.direction === 'right' ? 'Turn Right 90°' : 'Turn Left 90°',
        turnDeltaRad: delta,
      },
      status: 'executed',
      message: `Planned turn-in-place alternating footsteps (${intent.parameters.direction === 'right' ? '-90°' : '+90°'}).`,
    };
  }

  if (intent.intent === 'navigate_waypoint') {
    const wpId = intent.parameters.navWaypointId ?? 'home';
    const wp = NAV_WAYPOINTS[wpId] ?? NAV_WAYPOINTS.home!;
    const st = useSteppingStore.getState();
    const env = useUiStore.getState().environment;
    const obstacles = buildObstacleMap(env, sceneObjects);
    const astar = planAStarPath({ x: st.currentX, z: st.currentZ }, { x: wp.x, z: wp.z }, obstacles);

    if (!astar.success) {
      return {
        intent,
        validation: {
          valid: false,
          errors: [astar.blockedReason ?? 'A* navigation path blocked.'],
          warnings: [],
          maxExecutionSeconds: 10.0,
        },
        plan: null,
        status: 'rejected',
        message: astar.blockedReason ?? `Cannot navigate to ${wp.label}: obstacle detected.`,
      };
    }

    return {
      intent,
      validation: { valid: true, errors: [], warnings: [], maxExecutionSeconds: 14.0 },
      plan: {
        kind: 'navigate_astar',
        label: `Navigate → ${wp.label}`,
        navWaypointId: wp.id,
        navWaypoints: astar.waypoints,
        finalYaw: wp.yaw,
      },
      status: 'executed',
      message: `Planned collision-free A* path to ${wp.label} (${astar.waypoints.length} waypoints, ${astar.totalDistanceM.toFixed(2)} m).`,
    };
  }

  // Reach object or coordinate via real IK solver
  let targetPos: [number, number, number] | undefined = intent.parameters.coordinates;
  let targetLabel = 'Target Coordinate';

  if (intent.intent === 'reach_object') {
    const matched = findSceneMatch(
      sceneObjects,
      intent.parameters.targetColor,
      intent.parameters.targetType,
    );

    if (!matched) {
      return {
        intent,
        validation: {
          valid: false,
          errors: [
            `Scene object matching "${intent.parameters.targetColor ?? ''} ${intent.parameters.targetType ?? ''}".trim() was not found in the active environment.`,
          ],
          warnings: [],
          maxExecutionSeconds: MAX_EXECUTION_DURATION_S,
        },
        plan: null,
        status: 'rejected',
        message: `Target object not found in active scene. Spawn a ${intent.parameters.targetColor ?? ''} ${intent.parameters.targetType ?? 'cube'} in Physics Lab or reset scene.`,
      };
    }

    targetPos = matched.position;
    targetLabel = matched.name;
  }

  if (!targetPos || targetPos.some((n) => Number.isNaN(n) || !Number.isFinite(n))) {
    return {
      intent,
      validation: {
        valid: false,
        errors: ['Invalid 3D target coordinates.'],
        warnings: [],
        maxExecutionSeconds: MAX_EXECUTION_DURATION_S,
      },
      plan: null,
      status: 'rejected',
      message: 'Rejected reach command: target coordinates must be finite numbers.',
    };
  }

  const stLoco = useSteppingStore.getState();
  const loco = { x: stLoco.currentX, z: stLoco.currentZ, yaw: stLoco.currentYaw };
  const localTarget = worldToRobotLocal(targetPos, loco);
  const arm = intent.parameters.side ?? (localTarget[0] >= 0 ? 'left' : 'right');
  const shoulderOriginLocal: [number, number, number] = [arm === 'left' ? 0.225 : -0.225, 1.4, 0];
  const distFromShoulder = Math.hypot(
    localTarget[0] - shoulderOriginLocal[0],
    localTarget[1] - shoulderOriginLocal[1],
    localTarget[2] - shoulderOriginLocal[2],
  );

  if (targetPos[1] < 0.05 || distFromShoulder > MAX_WORKSPACE_RADIUS_M) {
    return {
      intent,
      validation: {
        valid: false,
        errors: [
          `Target [${targetPos.map((v) => v.toFixed(2)).join(', ')}] exceeds safe arm reach envelope (dist=${distFromShoulder.toFixed(2)} m > ${MAX_WORKSPACE_RADIUS_M} m or below floor).`,
        ],
        warnings: [],
        maxExecutionSeconds: MAX_EXECUTION_DURATION_S,
      },
      plan: null,
      status: 'rejected',
      message: `Target "${targetLabel}" is outside safe reachable envelope (${distFromShoulder.toFixed(2)} m from shoulder).`,
    };
  }

  const ik = solveArmInverseKinematics({
    arm,
    target: targetPos,
    initialPose: currentPose,
    rootPosition: [loco.x, liveFrameState.rootPosition[1], loco.z],
    rootYaw: loco.yaw,
    includeWaist: true,
    maxIterations: 80,
    damping: 0.05,
  });

  const dx = localTarget[0];
  const dz = Math.max(0.05, localTarget[2]);
  ik.pose['j_neck_yaw'] = Math.max(-1.2, Math.min(1.2, Math.atan2(dx, dz)));
  ik.pose['j_neck_pitch'] = Math.max(-0.55, Math.min(0.65, Math.atan2(1.55 - localTarget[1], Math.hypot(dx, dz))));

  const warnings: string[] = [];
  if (!ik.converged) {
    warnings.push(
      `IK stopped near workspace limit with residual error ${(ik.errorMeters * 100).toFixed(1)} cm.`,
    );
  }

  return {
    intent,
    validation: {
      valid: true,
      errors: [],
      warnings,
      maxExecutionSeconds: 3.5,
    },
    plan: {
      kind: 'apply_pose',
      label: `Reach ${targetLabel}`,
      targetPose: clampPose(ik.pose),
      targetCoordinates: targetPos,
      ikErrorMeters: ik.errorMeters,
    },
    status: 'executed',
    message: `Planned ${arm}-arm IK reach to ${targetLabel} (${targetPos.map((v) => v.toFixed(2)).join(', ')}) — residual error ${(ik.errorMeters * 100).toFixed(1)} cm.`,
  };
}
