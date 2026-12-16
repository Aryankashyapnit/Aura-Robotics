import { describe, expect, it, beforeEach } from 'vitest';
import { createNeutralPose } from '@/robotics/joints/jointConfig';
import {
  NAV_WAYPOINTS,
  buildObstacleMap,
  planAStarPath,
} from '@/robotics/navigation/aStarPlanner';
import {
  resetLocomotionToOrigin,
  stepLocomotionFrame,
  useSteppingStore,
} from '@/robotics/kinematics/steppingController';
import {
  planMissionCommand,
  splitMissionCommands,
  validateStructuredLlmAction,
} from '@/robotics/mission/commandPipeline';
import { useSimulationStore } from '@/stores/useSimulationStore';
import { createDefaultPlaygroundObjects } from '@/services/projectStorage';

describe('MK-04 Autonomous Navigation, Turning & Multi-Step Missions', () => {
  beforeEach(() => {
    useSimulationStore.getState().clearEmergencyStop();
    useSimulationStore.getState().setPlaying(true);
    resetLocomotionToOrigin();
  });

  it('plans collision-free A* path around workbench and rejects blocked/out-of-bounds goals', () => {
    const objs = createDefaultPlaygroundObjects();
    const obstacles = buildObstacleMap('white_lab', objs);

    const charger = NAV_WAYPOINTS.charging_station!;
    const plan = planAStarPath({ x: 0, z: 0 }, { x: charger.x, z: charger.z }, obstacles);
    expect(plan.success).toBe(true);
    expect(plan.waypoints.length).toBeGreaterThanOrEqual(1);
    expect(plan.totalDistanceM).toBeGreaterThan(0.8);

    // Out-of-bounds rejected
    const oob = planAStarPath({ x: 0, z: 0 }, { x: 4.0, z: 0 }, obstacles);
    expect(oob.success).toBe(false);
    expect(oob.blockedReason).toContain('outside floor boundaries');

    // Inside workbench rejected
    const blocked = planAStarPath({ x: 0, z: 0 }, { x: 0, z: 0.56 }, obstacles);
    expect(blocked.success).toBe(false);
    expect(blocked.blockedReason).toContain('obstructed');
  });

  it('executes controlled forward, backward, and turn-in-place alternating footsteps', () => {
    const st = useSteppingStore.getState();
    st.stepRelative(0.4);
    expect(useSteppingStore.getState().phase).toBe('stepping');

    for (let i = 0; i < 45; i++) {
      stepLocomotionFrame(0.05);
    }
    const afterFwd = useSteppingStore.getState();
    expect(afterFwd.phase).toBe('settled');
    expect(afterFwd.currentZ).toBeGreaterThan(0.32);
    expect(afterFwd.stepsCompleted).toBeGreaterThan(0);

    // Turn left 90 deg (requires ~4 steps * 0.52s = 2.08s)
    afterFwd.turnBy(Math.PI / 2);
    expect(useSteppingStore.getState().phase).toBe('turning');
    for (let i = 0; i < 55; i++) {
      stepLocomotionFrame(0.05);
    }
    const afterTurn = useSteppingStore.getState();
    expect(afterTurn.phase).toBe('settled');
    expect(Math.abs(afterTurn.currentYaw - Math.PI / 2)).toBeLessThan(0.08);
  });

  it('parses MK-04 navigation/voice commands and expands autonomous mission queue', () => {
    const pose = createNeutralPose();
    const objs = createDefaultPlaygroundObjects();

    const r1 = planMissionCommand('Walk forward', pose, objs);
    expect(r1.status).toBe('executed');
    expect(r1.plan?.kind).toBe('step_relative');

    const r2 = planMissionCommand('Turn left', pose, objs);
    expect(r2.status).toBe('executed');
    expect(r2.plan?.kind).toBe('turn_by');

    const r3 = planMissionCommand('Go to workstation two', pose, objs);
    expect(r3.status).toBe('executed');
    expect(r3.plan?.kind).toBe('navigate_astar');

    const r4 = planMissionCommand('Return to the charging station', pose, objs);
    expect(r4.status).toBe('executed');
    expect(r4.plan?.kind).toBe('navigate_astar');

    const segments = splitMissionCommands('Run autonomous mission');
    expect(segments.length).toBe(4);
    expect(segments[0]).toContain('workstation one');
    expect(segments[2]).toContain('Pick up the red cube');
    expect(segments[3]).toContain('starting position');
  });

  it('validates MK-04 structured LLM navigation and stepping schemas strictly', () => {
    const okNav = validateStructuredLlmAction({
      kind: 'navigate_astar',
      label: 'Go to WS-2',
      navWaypointId: 'workstation_2',
    });
    expect(okNav.ok).toBe(true);

    const badStep = validateStructuredLlmAction({
      kind: 'step_relative',
      label: 'Too far',
      stepDistanceMeters: 12.0,
    });
    expect(badStep.ok).toBe(false);
  });
});
