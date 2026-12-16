import * as THREE from 'three';
import type { ContactPoint, PoseMap, StabilityState } from '@/types/robotics';
import { JOINT_MAP, clampJointAngle } from '@/robotics/joints/jointConfig';
import { LINK_MASS_SPECS, TOTAL_CONCEPTUAL_MASS_KG } from '@/robotics/model/robotSpec';

export interface LinkTransformMap {
  [linkId: string]: THREE.Matrix4;
}

export interface KinematicsResult {
  linkTransforms: LinkTransformMap;
  endEffectors: {
    headCamera: [number, number, number];
    headForward: [number, number, number];
    leftHand: [number, number, number];
    rightHand: [number, number, number];
    leftFoot: [number, number, number];
    rightFoot: [number, number, number];
  };
  comWorld: [number, number, number];
}

function rotMat(axis: 'x' | 'y' | 'z', angle: number): THREE.Matrix4 {
  const m = new THREE.Matrix4();
  if (axis === 'x') return m.makeRotationX(angle);
  if (axis === 'y') return m.makeRotationY(angle);
  return m.makeRotationZ(angle);
}

function transMat(x: number, y: number, z: number): THREE.Matrix4 {
  return new THREE.Matrix4().makeTranslation(x, y, z);
}

/**
 * Exact analytic Forward Kinematics matching the Blender-exported AURA MK-01 hierarchy
 * in Three.js Y-up coordinates (+Y up, +Z forward, +X robot left, -X robot right).
 */
export function computeForwardKinematics(
  pose: PoseMap,
  rootPosition: [number, number, number] = [0, 0, 0],
  rootQuaternion: [number, number, number, number] = [0, 0, 0, 1],
): KinematicsResult {
  const angle = (id: string) => clampJointAngle(id, pose[id] ?? JOINT_MAP[id]?.defaultAngle ?? 0);

  const rootMat = new THREE.Matrix4().compose(
    new THREE.Vector3(...rootPosition),
    new THREE.Quaternion(...rootQuaternion),
    new THREE.Vector3(1, 1, 1),
  );

  // Pelvis root at (0, 0.910, 0)
  const link_pelvis = rootMat.clone().multiply(transMat(0, 0.910, 0));

  // Waist (at +0.075 above pelvis => 0.985)
  const link_torso = link_pelvis
    .clone()
    .multiply(transMat(0, 0.075, 0))
    .multiply(rotMat('y', angle('j_waist_yaw')))
    .multiply(rotMat('x', angle('j_waist_pitch')))
    .multiply(rotMat('z', angle('j_waist_roll')));

  // Neck & Head (at +0.490 above waist => 1.475)
  const link_head = link_torso
    .clone()
    .multiply(transMat(0, 0.490, 0))
    .multiply(rotMat('y', angle('j_neck_yaw')))
    .multiply(rotMat('x', angle('j_neck_pitch')));

  // Arms
  const solveArm = (side: 'l' | 'r') => {
    const sx = side === 'l' ? 1 : -1;
    const upper = link_torso
      .clone()
      .multiply(transMat(sx * 0.225, 0.415, 0))
      .multiply(rotMat('x', angle(`j_${side}_shoulder_pitch`)))
      .multiply(rotMat('z', angle(`j_${side}_shoulder_roll`)))
      .multiply(rotMat('y', angle(`j_${side}_shoulder_yaw`)));

    const forearm = upper
      .clone()
      .multiply(transMat(0, -0.295, 0))
      .multiply(rotMat('x', angle(`j_${side}_elbow_pitch`)))
      .multiply(rotMat('y', angle(`j_${side}_forearm_roll`)));

    const hand = forearm
      .clone()
      .multiply(transMat(0, -0.265, 0))
      .multiply(rotMat('x', angle(`j_${side}_wrist_pitch`)))
      .multiply(rotMat('z', angle(`j_${side}_wrist_roll`)));

    return { upper, forearm, hand };
  };

  const lArm = solveArm('l');
  const rArm = solveArm('r');

  // Legs
  const solveLeg = (side: 'l' | 'r') => {
    const sx = side === 'l' ? 1 : -1;
    const thigh = link_pelvis
      .clone()
      .multiply(transMat(sx * 0.105, -0.010, 0))
      .multiply(rotMat('y', angle(`j_${side}_hip_yaw`)))
      .multiply(rotMat('z', angle(`j_${side}_hip_roll`)))
      .multiply(rotMat('x', angle(`j_${side}_hip_pitch`)));

    const shin = thigh
      .clone()
      .multiply(transMat(0, -0.420, 0))
      .multiply(rotMat('x', angle(`j_${side}_knee_pitch`)));

    const foot = shin
      .clone()
      .multiply(transMat(0, -0.405, 0))
      .multiply(rotMat('x', angle(`j_${side}_ankle_pitch`)))
      .multiply(rotMat('z', angle(`j_${side}_ankle_roll`)));

    return { thigh, shin, foot };
  };

  const lLeg = solveLeg('l');
  const rLeg = solveLeg('r');

  const linkTransforms: LinkTransformMap = {
    link_pelvis,
    link_torso,
    link_head,
    link_l_upper_arm: lArm.upper,
    link_l_forearm: lArm.forearm,
    link_l_hand: lArm.hand,
    link_r_upper_arm: rArm.upper,
    link_r_forearm: rArm.forearm,
    link_r_hand: rArm.hand,
    link_l_thigh: lLeg.thigh,
    link_l_shin: lLeg.shin,
    link_l_foot: lLeg.foot,
    link_r_thigh: rLeg.thigh,
    link_r_shin: rLeg.shin,
    link_r_foot: rLeg.foot,
  };

  const extractPos = (m: THREE.Matrix4, offset: [number, number, number]): [number, number, number] => {
    const v = new THREE.Vector3(...offset).applyMatrix4(m);
    return [v.x, v.y, v.z];
  };

  const headCamPos = extractPos(link_head, [0, 0.165, 0.095]);
  const headFwdVec = new THREE.Vector3(0, 0, 1)
    .applyMatrix4(new THREE.Matrix4().extractRotation(link_head))
    .normalize();

  // Compute Center of Mass across all weighted links
  const comAcc = new THREE.Vector3();
  for (const spec of LINK_MASS_SPECS) {
    const m = linkTransforms[spec.linkId];
    if (!m) continue;
    const linkCom = new THREE.Vector3(...spec.localComOffset).applyMatrix4(m);
    comAcc.addScaledVector(linkCom, spec.conceptualMassKg);
  }
  comAcc.divideScalar(TOTAL_CONCEPTUAL_MASS_KG);

  return {
    linkTransforms,
    endEffectors: {
      headCamera: headCamPos,
      headForward: [headFwdVec.x, headFwdVec.y, headFwdVec.z],
      leftHand: extractPos(lArm.hand, [0, -0.09, 0]),
      rightHand: extractPos(rArm.hand, [0, -0.09, 0]),
      leftFoot: extractPos(lLeg.foot, [0, -0.075, 0.03]),
      rightFoot: extractPos(rLeg.foot, [0, -0.075, 0.03]),
    },
    comWorld: [comAcc.x, comAcc.y, comAcc.z],
  };
}

export interface IkSolveOptions {
  arm: 'left' | 'right';
  target: [number, number, number];
  initialPose: PoseMap;
  damping?: number;
  stepSize?: number;
  maxIterations?: number;
  toleranceMeters?: number;
  includeWaist?: boolean;
}

export interface IkSolveResult {
  pose: PoseMap;
  finalPosition: [number, number, number];
  errorMeters: number;
  converged: boolean;
  iterationsUsed: number;
}

/**
 * Numerical 3D Jacobian-transpose / Damped Least Squares (Levenberg-Marquardt)
 * Inverse Kinematics solver for AURA MK-01 arm chains with strict joint-limit projection.
 */
export function solveArmInverseKinematics(options: IkSolveOptions): IkSolveResult {
  const {
    arm,
    target,
    initialPose,
    damping = 0.06,
    stepSize = 0.75,
    maxIterations = 60,
    toleranceMeters = 0.015,
    includeWaist = false,
  } = options;

  const side = arm === 'left' ? 'l' : 'r';
  const activeJointIds = [
    ...(includeWaist ? ['j_waist_yaw', 'j_waist_pitch'] : []),
    `j_${side}_shoulder_pitch`,
    `j_${side}_shoulder_roll`,
    `j_${side}_shoulder_yaw`,
    `j_${side}_elbow_pitch`,
    `j_${side}_forearm_roll`,
    `j_${side}_wrist_pitch`,
  ];

  const pose: PoseMap = { ...initialPose };
  const targetVec = new THREE.Vector3(...target);
  const eps = 1e-4;
  const lambdaSq = damping * damping;

  const getEE = (p: PoseMap): THREE.Vector3 => {
    const fk = computeForwardKinematics(p);
    return new THREE.Vector3(...(arm === 'left' ? fk.endEffectors.leftHand : fk.endEffectors.rightHand));
  };

  let ee = getEE(pose);
  let error = ee.distanceTo(targetVec);
  let iter = 0;

  while (iter < maxIterations && error > toleranceMeters) {
    iter++;
    const errVec = targetVec.clone().sub(ee);

    // Build 3 x N Jacobian by finite difference
    const cols: THREE.Vector3[] = [];
    for (const jId of activeJointIds) {
      const orig = pose[jId] ?? JOINT_MAP[jId]?.defaultAngle ?? 0;
      const perturbed = clampJointAngle(jId, orig + eps);
      const actualDelta = perturbed - orig;
      if (Math.abs(actualDelta) < 1e-6) {
        // At upper limit, differentiate backward
        const back = clampJointAngle(jId, orig - eps);
        const backDelta = back - orig;
        if (Math.abs(backDelta) < 1e-6) {
          cols.push(new THREE.Vector3(0, 0, 0));
          continue;
        }
        pose[jId] = back;
        const eeBack = getEE(pose);
        pose[jId] = orig;
        cols.push(eeBack.sub(ee).divideScalar(backDelta));
      } else {
        pose[jId] = perturbed;
        const eeFwd = getEE(pose);
        pose[jId] = orig;
        cols.push(eeFwd.sub(ee).divideScalar(actualDelta));
      }
    }

    // Solve (J J^T + lambda^2 I) y = errVec for 3x3 system, then dq = J^T y
    const A = [
      [lambdaSq, 0, 0],
      [0, lambdaSq, 0],
      [0, 0, lambdaSq],
    ];
    for (const c of cols) {
      A[0]![0]! += c.x * c.x;
      A[0]![1]! += c.x * c.y;
      A[0]![2]! += c.x * c.z;
      A[1]![0]! += c.y * c.x;
      A[1]![1]! += c.y * c.y;
      A[1]![2]! += c.y * c.z;
      A[2]![0]! += c.z * c.x;
      A[2]![1]! += c.z * c.y;
      A[2]![2]! += c.z * c.z;
    }

    const m3 = new THREE.Matrix3().set(
      A[0]![0]!, A[0]![1]!, A[0]![2]!,
      A[1]![0]!, A[1]![1]!, A[1]![2]!,
      A[2]![0]!, A[2]![1]!, A[2]![2]!,
    );
    const inv = m3.clone().invert();
    const y = errVec.clone().applyMatrix3(inv);

    for (let k = 0; k < activeJointIds.length; k++) {
      const jId = activeJointIds[k]!;
      const dq = cols[k]!.dot(y) * stepSize;
      const cur = pose[jId] ?? JOINT_MAP[jId]?.defaultAngle ?? 0;
      pose[jId] = clampJointAngle(jId, cur + dq);
    }

    ee = getEE(pose);
    error = ee.distanceTo(targetVec);
  }

  return {
    pose,
    finalPosition: [ee.x, ee.y, ee.z],
    errorMeters: error,
    converged: error <= toleranceMeters,
    iterationsUsed: iter,
  };
}

/**
 * Computes 2D convex hull (Monotone Chain) for the support polygon on the XZ ground plane.
 */
export function computeConvexHull2D(points: [number, number][]): [number, number][] {
  if (points.length <= 2) return points;
  const sorted = [...points].sort((a, b) => (a[0] !== b[0] ? a[0] - b[0] : a[1] - b[1]));

  const cross = (o: [number, number], a: [number, number], b: [number, number]) =>
    (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);

  const lower: [number, number][] = [];
  for (const p of sorted) {
    while (lower.length >= 2 && cross(lower[lower.length - 2]!, lower[lower.length - 1]!, p) <= 0) {
      lower.pop();
    }
    lower.push(p);
  }

  const upper: [number, number][] = [];
  for (let i = sorted.length - 1; i >= 0; i--) {
    const p = sorted[i]!;
    while (upper.length >= 2 && cross(upper[upper.length - 2]!, upper[upper.length - 1]!, p) <= 0) {
      upper.pop();
    }
    upper.push(p);
  }

  lower.pop();
  upper.pop();
  return lower.concat(upper);
}

/**
 * Checks whether a 2D point lies inside a convex polygon and returns signed distance to nearest edge.
 */
export function pointInConvexPolygon(
  point: [number, number],
  polygon: [number, number][],
): { inside: boolean; marginMeters: number } {
  if (polygon.length < 3) return { inside: false, marginMeters: -1 };
  let inside = true;
  let minSignedDist = Infinity;

  for (let i = 0; i < polygon.length; i++) {
    const a = polygon[i]!;
    const b = polygon[(i + 1) % polygon.length]!;
    const ex = b[0] - a[0];
    const ez = b[1] - a[1];
    const len = Math.hypot(ex, ez);
    if (len < 1e-8) continue;
    // Counter-clockwise hull: interior is on left of edge (a->b)
    const crossVal = ex * (point[1] - a[1]) - ez * (point[0] - a[0]);
    const signedDist = crossVal / len;
    if (signedDist < 0) inside = false;
    minSignedDist = Math.min(minSignedDist, signedDist);
  }

  return {
    inside,
    marginMeters: minSignedDist === Infinity ? -1 : minSignedDist,
  };
}

/**
 * Computes Center of Mass across all weighted links directly from world link transforms.
 */
export function computeComFromLinkTransforms(linkTransforms: LinkTransformMap): [number, number, number] {
  const comAcc = new THREE.Vector3();
  let totalMass = 0;
  for (const spec of LINK_MASS_SPECS) {
    const m = linkTransforms[spec.linkId];
    if (!m) continue;
    const linkCom = new THREE.Vector3(...spec.localComOffset).applyMatrix4(m);
    comAcc.addScaledVector(linkCom, spec.conceptualMassKg);
    totalMass += spec.conceptualMassKg;
  }
  if (totalMass > 0) {
    comAcc.divideScalar(totalMass);
  }
  return [comAcc.x, comAcc.y, comAcc.z];
}

/**
 * Computes full static stability metrics (COM world, support polygon convex hull,
 * edge margin, torso orientation, and foot contacts) from any link transform map
 * (works identically for kinematic FK transforms and live Rapier dynamic bodies).
 */
export function computeStabilityFromLinks(
  linkTransforms: LinkTransformMap,
  contactOverrides?: { left?: boolean; right?: boolean },
): StabilityState {
  const footCornerOffsets: [number, number, number][] = [
    [-0.046, -0.075, -0.068],
    [0.046, -0.075, -0.068],
    [-0.046, -0.075, 0.132],
    [0.046, -0.075, 0.132],
  ];

  const getFootCorners = (footMat: THREE.Matrix4 | undefined) => {
    if (!footMat) return [] as [number, number, number][];
    return footCornerOffsets.map((off) => {
      const v = new THREE.Vector3(...off).applyMatrix4(footMat);
      return [v.x, v.y, v.z] as [number, number, number];
    });
  };

  const lFootMat = linkTransforms['link_l_foot'];
  const rFootMat = linkTransforms['link_r_foot'];
  const lCorners = getFootCorners(lFootMat);
  const rCorners = getFootCorners(rFootMat);

  const lMinY = lCorners.length > 0 ? Math.min(...lCorners.map((c) => c[1])) : 1;
  const rMinY = rCorners.length > 0 ? Math.min(...rCorners.map((c) => c[1])) : 1;

  const leftFootContact = contactOverrides?.left ?? lMinY <= 0.025;
  const rightFootContact = contactOverrides?.right ?? rMinY <= 0.025;

  const extractPos = (m: THREE.Matrix4 | undefined, offset: [number, number, number]): [number, number, number] => {
    if (!m) return [0, 0, 0];
    const v = new THREE.Vector3(...offset).applyMatrix4(m);
    return [v.x, v.y, v.z];
  };

  const lFootPos = extractPos(lFootMat, [0, -0.075, 0.03]);
  const rFootPos = extractPos(rFootMat, [0, -0.075, 0.03]);

  const activeGroundPts: [number, number][] = [];
  const contactPoints: ContactPoint[] = [];

  if (leftFootContact) {
    for (const c of lCorners) activeGroundPts.push([c[0], c[2]]);
    contactPoints.push({
      foot: 'left',
      position: lFootPos,
      normalForceN: rightFootContact ? (TOTAL_CONCEPTUAL_MASS_KG * 9.81) * 0.5 : TOTAL_CONCEPTUAL_MASS_KG * 9.81,
      inContact: true,
    });
  } else {
    contactPoints.push({
      foot: 'left',
      position: lFootPos,
      normalForceN: 0,
      inContact: false,
    });
  }

  if (rightFootContact) {
    for (const c of rCorners) activeGroundPts.push([c[0], c[2]]);
    contactPoints.push({
      foot: 'right',
      position: rFootPos,
      normalForceN: leftFootContact ? (TOTAL_CONCEPTUAL_MASS_KG * 9.81) * 0.5 : TOTAL_CONCEPTUAL_MASS_KG * 9.81,
      inContact: true,
    });
  } else {
    contactPoints.push({
      foot: 'right',
      position: rFootPos,
      normalForceN: 0,
      inContact: false,
    });
  }

  const comWorld = computeComFromLinkTransforms(linkTransforms);
  const supportPolygon = computeConvexHull2D(activeGroundPts);
  const comGroundProjection: [number, number] = [comWorld[0], comWorld[2]];
  const check = pointInConvexPolygon(comGroundProjection, supportPolygon);

  const torsoMat = linkTransforms['link_torso'];
  const torsoEuler = torsoMat ? new THREE.Euler().setFromRotationMatrix(torsoMat, 'YXZ') : new THREE.Euler();
  const rad2deg = 180 / Math.PI;

  return {
    comWorld,
    comGroundProjection,
    supportPolygon,
    isStaticallyStable: (leftFootContact || rightFootContact) && check.inside,
    marginToEdgeMeters: check.marginMeters,
    leftFootContact,
    rightFootContact,
    contactPoints,
    bodyOrientationDeg: [torsoEuler.x * rad2deg, torsoEuler.y * rad2deg, torsoEuler.z * rad2deg],
  };
}

/**
 * Estimates static stability from FK transforms and foot contacts.
 * Note: Static COM projection inside the support polygon is a simplified static indicator,
 * NOT equivalent to full dynamic bipedal balance (ZMP/centroidal momentum).
 */
export function computeStabilityState(
  pose: PoseMap,
  rootPosition: [number, number, number] = [0, 0, 0],
  rootQuaternion: [number, number, number, number] = [0, 0, 0, 1],
  contactOverrides?: { left?: boolean; right?: boolean },
): StabilityState {
  const fk = computeForwardKinematics(pose, rootPosition, rootQuaternion);
  return computeStabilityFromLinks(fk.linkTransforms, contactOverrides);
}
