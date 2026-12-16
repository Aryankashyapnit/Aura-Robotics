import type { EnvironmentPreset, PlaygroundObject } from '@/types/robotics';
import type { Waypoint2D } from '@/robotics/kinematics/steppingController';

export interface NavWaypointTarget {
  id: string;
  label: string;
  x: number;
  z: number;
  yaw: number;
}

export interface ObstacleBox2D {
  id: string;
  minX: number;
  maxX: number;
  minZ: number;
  maxZ: number;
}

export interface AStarPlanResult {
  success: boolean;
  waypoints: Waypoint2D[];
  totalDistanceM: number;
  expandedNodes: number;
  blockedReason?: string;
}

export const NAV_WAYPOINTS: Record<string, NavWaypointTarget> = {
  home: { id: 'home', label: 'Home Origin', x: 0.0, z: 0.0, yaw: 0.0 },
  workstation_1: { id: 'workstation_1', label: 'Workstation 1 (Main Workbench)', x: 0.0, z: 0.04, yaw: 0.0 },
  workstation_2: { id: 'workstation_2', label: 'Workstation 2 (Calibration Bay)', x: 0.88, z: 0.42, yaw: 0.45 },
  charging_station: { id: 'charging_station', label: 'Charging Station', x: 0.88, z: -0.52, yaw: -2.4 },
  storage_rack: { id: 'storage_rack', label: 'Storage Rack', x: -1.12, z: -0.15, yaw: -Math.PI / 2 },
};

const ARENA_MIN = -2.4;
const ARENA_MAX = 2.4;
const ROBOT_RADIUS_M = 0.15;

export function buildObstacleMap(
  env: EnvironmentPreset,
  playgroundObjects: PlaygroundObject[],
): ObstacleBox2D[] {
  const boxes: ObstacleBox2D[] = [];

  if (env === 'white_lab') {
    boxes.push(
      { id: 'charging_dock', minX: 1.15, maxX: 1.65, minZ: -1.25, maxZ: -0.75 },
      { id: 'storage_rack', minX: -2.15, maxX: -1.42, minZ: -0.82, maxZ: 0.52 },
      { id: 'calibration_stand', minX: 1.02, maxX: 1.34, minZ: 0.76, maxZ: 1.08 },
    );
  } else if (env === 'warehouse') {
    boxes.push(
      { id: 'charging_dock', minX: 1.22, maxX: 1.72, minZ: -1.42, maxZ: -0.92 },
      { id: 'storage_rack_1', minX: -2.30, maxX: -1.58, minZ: -1.15, maxZ: 0.15 },
      { id: 'storage_rack_2', minX: -2.30, maxX: -1.58, minZ: 0.45, maxZ: 1.70 },
      { id: 'bollard_1', minX: 1.56, maxX: 1.74, minZ: 1.46, maxZ: 1.64 },
      { id: 'bollard_2', minX: -1.64, maxX: -1.46, minZ: 1.56, maxZ: 1.74 },
    );
  } else {
    boxes.push({ id: 'calibration_stand', minX: 1.02, maxX: 1.34, minZ: 0.76, maxZ: 1.08 });
  }

  for (const obj of playgroundObjects) {
    // Small graspable props on top of the workbench don't block floor navigation separately from the workbench
    if (obj.position[1] > 0.45 && (obj.type === 'cube' || obj.type === 'sphere' || obj.type === 'container')) {
      continue;
    }
    const hx = obj.scale[0] * 0.5;
    const hz = obj.scale[2] * 0.5;
    boxes.push({
      id: obj.id,
      minX: obj.position[0] - hx,
      maxX: obj.position[0] + hx,
      minZ: obj.position[2] - hz,
      maxZ: obj.position[2] + hz,
    });
  }

  return boxes;
}

export function isPointBlocked(
  x: number,
  z: number,
  obstacles: ObstacleBox2D[],
  margin = ROBOT_RADIUS_M,
): boolean {
  if (x < ARENA_MIN || x > ARENA_MAX || z < ARENA_MIN || z > ARENA_MAX) return true;
  for (const b of obstacles) {
    if (
      x >= b.minX - margin &&
      x <= b.maxX + margin &&
      z >= b.minZ - margin &&
      z <= b.maxZ + margin
    ) {
      return true;
    }
  }
  return false;
}

function lineOfSightClear(
  a: Waypoint2D,
  b: Waypoint2D,
  obstacles: ObstacleBox2D[],
  margin = ROBOT_RADIUS_M,
): boolean {
  const dist = Math.hypot(b.x - a.x, b.z - a.z);
  const steps = Math.max(2, Math.ceil(dist / 0.08));
  for (let i = 1; i < steps; i++) {
    const t = i / steps;
    const x = a.x + (b.x - a.x) * t;
    const z = a.z + (b.z - a.z) * t;
    if (isPointBlocked(x, z, obstacles, margin)) return false;
  }
  return true;
}

/**
 * 8-connected A* path planner with line-of-sight string-pulling smoothing.
 */
export function planAStarPath(
  start: Waypoint2D,
  goal: Waypoint2D,
  obstacles: ObstacleBox2D[],
  gridRes = 0.2,
): AStarPlanResult {
  if (goal.x < ARENA_MIN || goal.x > ARENA_MAX || goal.z < ARENA_MIN || goal.z > ARENA_MAX) {
    return {
      success: false,
      waypoints: [],
      totalDistanceM: 0,
      expandedNodes: 0,
      blockedReason: `Target [${goal.x.toFixed(2)}, ${goal.z.toFixed(2)}] m lies outside floor boundaries [${ARENA_MIN}, ${ARENA_MAX}] m.`,
    };
  }

  if (isPointBlocked(goal.x, goal.z, obstacles, ROBOT_RADIUS_M * 0.85)) {
    return {
      success: false,
      waypoints: [],
      totalDistanceM: 0,
      expandedNodes: 0,
      blockedReason: `Target [${goal.x.toFixed(2)}, ${goal.z.toFixed(2)}] m is obstructed by an obstacle or workstation.`,
    };
  }

  if (lineOfSightClear(start, goal, obstacles, ROBOT_RADIUS_M * 0.85)) {
    const d = Math.hypot(goal.x - start.x, goal.z - start.z);
    return {
      success: true,
      waypoints: [{ x: goal.x, z: goal.z }],
      totalDistanceM: Number(d.toFixed(3)),
      expandedNodes: 1,
    };
  }

  const cols = Math.round((ARENA_MAX - ARENA_MIN) / gridRes) + 1;
  const toGrid = (v: number) =>
    Math.max(0, Math.min(cols - 1, Math.round((v - ARENA_MIN) / gridRes)));
  const toWorld = (i: number) => Number((ARENA_MIN + i * gridRes).toFixed(3));

  const sx = toGrid(start.x);
  const sz = toGrid(start.z);
  const gx = toGrid(goal.x);
  const gz = toGrid(goal.z);

  const key = (ix: number, iz: number) => `${ix},${iz}`;
  const startKey = key(sx, sz);
  const goalKey = key(gx, gz);

  const open: Array<{ ix: number; iz: number; f: number }> = [
    { ix: sx, iz: sz, f: Math.hypot(gx - sx, gz - sz) },
  ];
  const gScore = new Map<string, number>([[startKey, 0]]);
  const cameFrom = new Map<string, { ix: number; iz: number }>();
  const closed = new Set<string>();
  let expandedNodes = 0;

  const dirs = [
    [1, 0, 1],
    [-1, 0, 1],
    [0, 1, 1],
    [0, -1, 1],
    [1, 1, Math.SQRT2],
    [1, -1, Math.SQRT2],
    [-1, 1, Math.SQRT2],
    [-1, -1, Math.SQRT2],
  ];

  while (open.length > 0) {
    open.sort((a, b) => a.f - b.f);
    const cur = open.shift()!;
    const ck = key(cur.ix, cur.iz);
    if (closed.has(ck)) continue;
    closed.add(ck);
    expandedNodes++;

    if (ck === goalKey) {
      const rawPath: Waypoint2D[] = [];
      let traceKey = goalKey;
      let tx = gx;
      let tz = gz;
      while (traceKey !== startKey) {
        rawPath.unshift({ x: toWorld(tx), z: toWorld(tz) });
        const prev = cameFrom.get(traceKey);
        if (!prev) break;
        tx = prev.ix;
        tz = prev.iz;
        traceKey = key(tx, tz);
      }
      if (rawPath.length > 0) {
        rawPath[rawPath.length - 1] = { x: goal.x, z: goal.z };
      } else {
        rawPath.push({ x: goal.x, z: goal.z });
      }

      // String-pull smoothing for natural straight diagonals
      const smoothed: Waypoint2D[] = [];
      let anchor: Waypoint2D = start;
      let idx = 0;
      while (idx < rawPath.length) {
        let furthest = idx;
        for (let j = rawPath.length - 1; j > idx; j--) {
          if (lineOfSightClear(anchor, rawPath[j]!, obstacles, ROBOT_RADIUS_M * 0.85)) {
            furthest = j;
            break;
          }
        }
        smoothed.push(rawPath[furthest]!);
        anchor = rawPath[furthest]!;
        idx = furthest + 1;
      }

      let totalDist = 0;
      let prevPt = start;
      for (const wp of smoothed) {
        totalDist += Math.hypot(wp.x - prevPt.x, wp.z - prevPt.z);
        prevPt = wp;
      }

      return {
        success: true,
        waypoints: smoothed,
        totalDistanceM: Number(totalDist.toFixed(3)),
        expandedNodes,
      };
    }

    for (const [dx, dz, cost] of dirs) {
      const nx = cur.ix + dx!;
      const nz = cur.iz + dz!;
      if (nx < 0 || nx >= cols || nz < 0 || nz >= cols) continue;
      const nk = key(nx, nz);
      if (closed.has(nk)) continue;

      const wx = toWorld(nx);
      const wz = toWorld(nz);
      if (nk !== startKey && isPointBlocked(wx, wz, obstacles, ROBOT_RADIUS_M * 0.85)) {
        continue;
      }

      const tentativeG = (gScore.get(ck) ?? Infinity) + cost!;
      if (tentativeG < (gScore.get(nk) ?? Infinity)) {
        cameFrom.set(nk, { ix: cur.ix, iz: cur.iz });
        gScore.set(nk, tentativeG);
        open.push({
          ix: nx,
          iz: nz,
          f: tentativeG + Math.hypot(gx - nx, gz - nz),
        });
      }
    }
  }

  return {
    success: false,
    waypoints: [],
    totalDistanceM: 0,
    expandedNodes,
    blockedReason: 'No collision-free A* path found to target.',
  };
}
