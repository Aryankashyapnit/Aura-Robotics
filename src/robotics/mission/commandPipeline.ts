import type { PlaygroundObject, PoseMap } from '@/types/robotics';
import { JOINT_MAP, clampPose, createNeutralPose, deg } from '@/robotics/joints/jointConfig';
import { solveArmInverseKinematics } from '@/robotics/kinematics/kinematics';

export type MissionIntentType =
  | 'raise_hand'
  | 'look_direction'
  | 'wave'
  | 'stand_upright'
  | 'reach_object'
  | 'reach_coordinate'
  | 'neutral_pose'
  | 'stop'
  | 'reset_simulation'
  | 'squat'
  | 'sit'
  | 'unsupported';

export interface ParsedIntent {
  rawCommand: string;
  intent: MissionIntentType;
  confidenceMode: 'deterministic_rule';
  parameters: {
    side?: 'left' | 'right';
    direction?: 'left' | 'right' | 'up' | 'down' | 'center';
    targetColor?: string;
    targetType?: string;
    coordinates?: [number, number, number];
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
  kind: 'apply_pose' | 'play_clip' | 'stop' | 'reset';
  label: string;
  clipId?: string;
  targetPose?: PoseMap;
  targetCoordinates?: [number, number, number];
  ikErrorMeters?: number;
}

export interface CommandExecutionReport {
  intent: ParsedIntent;
  validation: ValidationResult;
  plan: PlannedAction | null;
  status: 'executed' | 'rejected' | 'unsupported';
  message: string;
}

const MAX_WORKSPACE_RADIUS_M = 1.15;
const MAX_EXECUTION_DURATION_S = 10.0;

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
      reason: 'Empty command. Try "Raise your right hand", "Look left", "Wave", or "Reach toward the red cube".',
    };
  }

  if (/\b(emergency stop|e-stop|estop|halt|stop|freeze)\b/.test(norm)) {
    return { rawCommand, intent: 'stop', confidenceMode: 'deterministic_rule', parameters: {} };
  }

  if (/\b(reset simulation|reset sim|reset all|reboot sim)\b/.test(norm)) {
    return { rawCommand, intent: 'reset_simulation', confidenceMode: 'deterministic_rule', parameters: {} };
  }

  if (/\b(neutral|home pose|ready pose|return to neutral|default pose)\b/.test(norm)) {
    return { rawCommand, intent: 'neutral_pose', confidenceMode: 'deterministic_rule', parameters: {} };
  }

  if (/\b(stand upright|stand up|stand straight|zero pose)\b/.test(norm)) {
    return { rawCommand, intent: 'stand_upright', confidenceMode: 'deterministic_rule', parameters: {} };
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
        reason: 'Specify a head look direction: left, right, up, down, or forward.',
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

  // Reach toward named scene object: e.g. "reach toward the red cube"
  if (/\breach\b/.test(norm)) {
    const colors = ['red', 'green', 'blue', 'yellow', 'orange', 'white', 'gray', 'amber'];
    const types = ['cube', 'sphere', 'ball', 'table', 'platform', 'ramp', 'obstacle', 'box'];
    const foundColor = colors.find((c) => norm.includes(c));
    const foundType = types.find((t) => norm.includes(t));
    const side = norm.includes('left') ? 'left' : 'right';
    if (foundColor || foundType) {
      return {
        rawCommand,
        intent: 'reach_object',
        confidenceMode: 'deterministic_rule',
        parameters: { side, targetColor: foundColor, targetType: foundType },
      };
    }
  }

  return {
    rawCommand,
    intent: 'unsupported',
    confidenceMode: 'deterministic_rule',
    parameters: {},
    reason: `Unsupported command "${rawCommand}". Supported capabilities include pose/motion commands (raise hand, look left/right/up/down, wave, stand upright, squat, sit, neutral), reaching scene objects or coordinates, stop, and reset simulation. Autonomous walking, navigation, and unvalidated physical actions are not supported.`,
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
        errors: [intent.reason ?? 'Command not supported by AURA MK-01 command validator.'],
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
      message: 'Emergency stop engaged: playback halted and joint targets locked.',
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
    return {
      intent,
      validation: { valid: true, errors: [], warnings: [], maxExecutionSeconds: 4.0 },
      plan: { kind: 'play_clip', label: 'Squat Cycle', clipId: 'clip_squat' },
      status: 'executed',
      message: 'Executing keyframed Squat motion preset.',
    };
  }

  if (intent.intent === 'sit') {
    return {
      intent,
      validation: { valid: true, errors: [], warnings: [], maxExecutionSeconds: 3.0 },
      plan: { kind: 'play_clip', label: 'Seated Inspection', clipId: 'clip_sit' },
      status: 'executed',
      message: 'Executing Seated Inspection pose transition.',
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

  // Reach object or coordinate via real IK solver
  let targetPos: [number, number, number] | undefined = intent.parameters.coordinates;
  let targetLabel = 'Target Coordinate';

  if (intent.intent === 'reach_object') {
    const { targetColor, targetType } = intent.parameters;
    const matched = sceneObjects.find((obj) => {
      const typeOk =
        !targetType ||
        obj.type === targetType ||
        (targetType === 'box' && obj.type === 'cube') ||
        (targetType === 'ball' && obj.type === 'sphere') ||
        obj.name.toLowerCase().includes(targetType);
      const colorOk = !targetColor || colorMatches(obj.color, targetColor) || obj.name.toLowerCase().includes(targetColor);
      return typeOk && colorOk;
    });

    if (!matched) {
      return {
        intent,
        validation: {
          valid: false,
          errors: [
            `Scene object matching "${targetColor ?? ''} ${targetType ?? ''}".trim() was not found in the active environment.`,
          ],
          warnings: [],
          maxExecutionSeconds: MAX_EXECUTION_DURATION_S,
        },
        plan: null,
        status: 'rejected',
        message: `Target object not found in active scene. Spawn a ${targetColor ?? ''} ${targetType ?? 'cube'} in Physics Lab or reset scene.`,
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

  // Validate reach envelope from shoulder (~y=1.40)
  const shoulderOrigin: [number, number, number] = [intent.parameters.side === 'left' ? 0.225 : -0.225, 1.4, 0];
  const distFromShoulder = Math.hypot(
    targetPos[0] - shoulderOrigin[0],
    targetPos[1] - shoulderOrigin[1],
    targetPos[2] - shoulderOrigin[2],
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

  const arm = intent.parameters.side ?? (targetPos[0] >= 0 ? 'left' : 'right');
  const ik = solveArmInverseKinematics({
    arm,
    target: targetPos,
    initialPose: currentPose,
    includeWaist: true,
    maxIterations: 80,
    damping: 0.05,
  });

  // Also orient neck slightly toward target
  const dx = targetPos[0];
  const dz = Math.max(0.05, targetPos[2]);
  ik.pose['j_neck_yaw'] = Math.max(-1.2, Math.min(1.2, Math.atan2(dx, dz)));
  ik.pose['j_neck_pitch'] = Math.max(-0.55, Math.min(0.65, Math.atan2(1.55 - targetPos[1], Math.hypot(dx, dz))));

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
