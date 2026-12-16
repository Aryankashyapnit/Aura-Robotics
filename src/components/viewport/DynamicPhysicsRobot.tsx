import { useEffect, useRef } from 'react';
import { useFrame } from '@react-three/fiber';
import {
  CuboidCollider,
  RigidBody,
  interactionGroups,
  useRevoluteJoint,
  type RapierRigidBody,
} from '@react-three/rapier';
import * as THREE from 'three';
import { dynamicLinkMatrices, liveFrameState } from '@/robotics/model/liveFrameState';
import { JOINT_MAP } from '@/robotics/joints/jointConfig';
import { computeStabilityFromLinks } from '@/robotics/kinematics/kinematics';
import { LINK_MASS_SPECS } from '@/robotics/model/robotSpec';
import { useRobotStore } from '@/stores/useRobotStore';
import { useSimulationStore } from '@/stores/useSimulationStore';

// Group 1 = robot links; mask [0, 2] = collide with floor & playground objects (skip self-collision lockup)
const ROBOT_COLLISION_GROUPS = interactionGroups(1, [0, 2]);

function readBodyMatrix(body: RapierRigidBody | null, target: THREE.Matrix4) {
  if (!body) return;
  const t = body.translation();
  const r = body.rotation();
  target.compose(
    new THREE.Vector3(t.x, t.y, t.z),
    new THREE.Quaternion(r.x, r.y, r.z, r.w),
    new THREE.Vector3(1, 1, 1),
  );
}

/**
 * Articulated Rapier dynamic rigid-body humanoid for AURA MK-01.
 * Active only when simulationMode === 'dynamic'. Drives motorized revolute joints
 * and synchronizes world transforms back onto the visual GLB link nodes.
 */
export function DynamicPhysicsRobot() {
  const physicsConfig = useSimulationStore((s) => s.physicsConfig);
  const motorScale = physicsConfig.motorStrength;
  const dampingScale = physicsConfig.jointDamping;

  const pelvisRef = useRef<RapierRigidBody>(null!);
  const torsoRef = useRef<RapierRigidBody>(null!);
  const headRef = useRef<RapierRigidBody>(null!);

  const lUpperArmRef = useRef<RapierRigidBody>(null!);
  const lForearmRef = useRef<RapierRigidBody>(null!);
  const lHandRef = useRef<RapierRigidBody>(null!);

  const rUpperArmRef = useRef<RapierRigidBody>(null!);
  const rForearmRef = useRef<RapierRigidBody>(null!);
  const rHandRef = useRef<RapierRigidBody>(null!);

  const lThighRef = useRef<RapierRigidBody>(null!);
  const lShinRef = useRef<RapierRigidBody>(null!);
  const lFootRef = useRef<RapierRigidBody>(null!);

  const rThighRef = useRef<RapierRigidBody>(null!);
  const rShinRef = useRef<RapierRigidBody>(null!);
  const rFootRef = useRef<RapierRigidBody>(null!);

  const lFootContactsRef = useRef(0);
  const rFootContactsRef = useRef(0);

  // Sync dynamic friction/restitution parameters onto all active colliders cleanly without reset
  useEffect(() => {
    const fric = physicsConfig.friction;
    const rest = physicsConfig.restitution;
    const bodies = [
      pelvisRef.current,
      torsoRef.current,
      headRef.current,
      lUpperArmRef.current,
      lForearmRef.current,
      lHandRef.current,
      rUpperArmRef.current,
      rForearmRef.current,
      rHandRef.current,
      lThighRef.current,
      lShinRef.current,
      lFootRef.current,
      rThighRef.current,
      rShinRef.current,
      rFootRef.current,
    ];
    for (const body of bodies) {
      if (!body) continue;
      const isFoot = body === lFootRef.current || body === rFootRef.current;
      const count = body.numColliders();
      for (let i = 0; i < count; i++) {
        const col = body.collider(i);
        col.setFriction(isFoot ? Math.max(0.85, fric) : fric);
        col.setRestitution(isFoot ? rest * 0.25 : rest);
      }
    }
  }, [physicsConfig.friction, physicsConfig.restitution]);

  // Motorized joints matching AURA MK-01 dimensions
  const jWaist = useRevoluteJoint(pelvisRef, torsoRef, [[0, 0.075, 0], [0, 0, 0], [1, 0, 0], [-0.45, 0.78]]);
  const jNeck = useRevoluteJoint(torsoRef, headRef, [[0, 0.49, 0], [0, 0, 0], [0, 1, 0], [-1.2, 1.2]]);

  const jLShoulder = useRevoluteJoint(torsoRef, lUpperArmRef, [[0.225, 0.415, 0], [0, 0, 0], [1, 0, 0], [-2.85, 1.1]]);
  const jLElbow = useRevoluteJoint(lUpperArmRef, lForearmRef, [[0, -0.295, 0], [0, 0, 0], [1, 0, 0], [-2.35, 0.05]]);
  const jLWrist = useRevoluteJoint(lForearmRef, lHandRef, [[0, -0.265, 0], [0, 0, 0], [1, 0, 0], [-1.1, 1.1]]);

  const jRShoulder = useRevoluteJoint(torsoRef, rUpperArmRef, [[-0.225, 0.415, 0], [0, 0, 0], [1, 0, 0], [-2.85, 1.1]]);
  const jRElbow = useRevoluteJoint(rUpperArmRef, rForearmRef, [[0, -0.295, 0], [0, 0, 0], [1, 0, 0], [-2.35, 0.05]]);
  const jRWrist = useRevoluteJoint(rForearmRef, rHandRef, [[0, -0.265, 0], [0, 0, 0], [1, 0, 0], [-1.1, 1.1]]);

  const jLHip = useRevoluteJoint(pelvisRef, lThighRef, [[0.105, -0.01, 0], [0, 0, 0], [1, 0, 0], [-2.0, 0.6]]);
  const jLKnee = useRevoluteJoint(lThighRef, lShinRef, [[0, -0.42, 0], [0, 0, 0], [1, 0, 0], [-0.05, 2.35]]);
  const jLAnkle = useRevoluteJoint(lShinRef, lFootRef, [[0, -0.405, 0], [0, 0, 0], [1, 0, 0], [-0.78, 0.78]]);

  const jRHip = useRevoluteJoint(pelvisRef, rThighRef, [[-0.105, -0.01, 0], [0, 0, 0], [1, 0, 0], [-2.0, 0.6]]);
  const jRKnee = useRevoluteJoint(rThighRef, rShinRef, [[0, -0.42, 0], [0, 0, 0], [1, 0, 0], [-0.05, 2.35]]);
  const jRAnkle = useRevoluteJoint(rShinRef, rFootRef, [[0, -0.405, 0], [0, 0, 0], [1, 0, 0], [-0.78, 0.78]]);

  useFrame(() => {
    const robotState = useRobotStore.getState();
    const targets = robotState.targetAngles;
    const motorStrengths = robotState.motorStrengths;
    const jointDampings = robotState.jointDampings;
    const emergency = useSimulationStore.getState().emergencyStopped;

    const drive = (
      joint: React.RefObject<ReturnType<typeof useRevoluteJoint>['current']>,
      jointId: string,
      baseStiff: number,
      baseDamp: number,
      targetOffsetRad = 0,
    ) => {
      if (!joint.current) return;
      joint.current.setContactsEnabled(false);
      if (emergency) {
        joint.current.configureMotorVelocity(0, baseDamp * 3);
        return;
      }
      const jDef = JOINT_MAP[jointId];
      const rawKpRatio = jDef
        ? (motorStrengths[jointId] ?? jDef.defaultMotorStrength) / Math.max(1, jDef.defaultMotorStrength)
        : 1;
      const rawKdRatio = jDef
        ? (jointDampings[jointId] ?? jDef.defaultDamping) / Math.max(0.2, jDef.defaultDamping)
        : 1;
      // Keep AccelerationBased Rapier PD motor gains within 60 Hz explicit integration stability envelope
      const kpRatio = Math.max(0.3, Math.min(2.0, rawKpRatio));
      const kdRatio = Math.max(0.4, Math.min(2.5, rawKdRatio));
      const target = (targets[jointId] ?? 0) + targetOffsetRad;
      joint.current.configureMotorPosition(
        target,
        baseStiff * Math.min(2.0, motorScale) * kpRatio,
        baseDamp * dampingScale * kdRatio,
      );
    };

    // Closed-loop sagittal attitude stabilization (ankle/hip/waist pitch trim from torso & pelvis pitch)
    let ankleTrim = 0;
    let hipTrim = 0;
    let waistTrim = 0;
    const isUprightTarget =
      (targets['j_l_knee_pitch'] ?? 0) < 0.35 && (targets['j_r_knee_pitch'] ?? 0) < 0.35;
    if (!emergency && isUprightTarget && torsoRef.current && pelvisRef.current) {
      const tr = torsoRef.current.rotation();
      const tv = torsoRef.current.angvel();
      const torsoEuler = new THREE.Euler().setFromQuaternion(
        new THREE.Quaternion(tr.x, tr.y, tr.z, tr.w),
        'YXZ',
      );
      const pr = pelvisRef.current.rotation();
      const pelvisEuler = new THREE.Euler().setFromQuaternion(
        new THREE.Quaternion(pr.x, pr.y, pr.z, pr.w),
        'YXZ',
      );
      const bodyPitch = torsoEuler.x * 0.65 + pelvisEuler.x * 0.35;
      const comZ = liveFrameState.stability.comWorld[2];
      // Midfoot center lies at z = +0.025m; pull COM over midfoot & damp pitch rate
      ankleTrim = THREE.MathUtils.clamp(
        1.55 * bodyPitch + 0.24 * tv.x - 1.1 * (comZ - 0.025),
        -0.45,
        0.45,
      );
      hipTrim = THREE.MathUtils.clamp(0.45 * bodyPitch + 0.08 * tv.x, -0.25, 0.25);
      waistTrim = THREE.MathUtils.clamp(-0.6 * torsoEuler.x - 0.1 * tv.x, -0.25, 0.25);
    }

    drive(jWaist, 'j_waist_pitch', 320, 38, waistTrim);
    drive(jNeck, 'j_neck_yaw', 120, 22);
    drive(jLShoulder, 'j_l_shoulder_pitch', 150, 24);
    drive(jLElbow, 'j_l_elbow_pitch', 130, 22);
    drive(jLWrist, 'j_l_wrist_pitch', 90, 18);
    drive(jRShoulder, 'j_r_shoulder_pitch', 150, 24);
    drive(jRElbow, 'j_r_elbow_pitch', 130, 22);
    drive(jRWrist, 'j_r_wrist_pitch', 90, 18);
    drive(jLHip, 'j_l_hip_pitch', 420, 44, hipTrim);
    drive(jLKnee, 'j_l_knee_pitch', 420, 44);
    drive(jLAnkle, 'j_l_ankle_pitch', 460, 48, ankleTrim);
    drive(jRHip, 'j_r_hip_pitch', 420, 44, hipTrim);
    drive(jRKnee, 'j_r_knee_pitch', 420, 44);
    drive(jRAnkle, 'j_r_ankle_pitch', 460, 48, ankleTrim);

    // Sync world transforms for visual GLB links
    const entries: [string, RapierRigidBody | null][] = [
      ['link_pelvis', pelvisRef.current],
      ['link_torso', torsoRef.current],
      ['link_head', headRef.current],
      ['link_l_upper_arm', lUpperArmRef.current],
      ['link_l_forearm', lForearmRef.current],
      ['link_l_hand', lHandRef.current],
      ['link_r_upper_arm', rUpperArmRef.current],
      ['link_r_forearm', rForearmRef.current],
      ['link_r_hand', rHandRef.current],
      ['link_l_thigh', lThighRef.current],
      ['link_l_shin', lShinRef.current],
      ['link_l_foot', lFootRef.current],
      ['link_r_thigh', rThighRef.current],
      ['link_r_shin', rShinRef.current],
      ['link_r_foot', rFootRef.current],
    ];

    for (const [id, body] of entries) {
      if (!dynamicLinkMatrices[id]) dynamicLinkMatrices[id] = new THREE.Matrix4();
      readBodyMatrix(body, dynamicLinkMatrices[id]!);
    }

    const lHandMat = dynamicLinkMatrices['link_l_hand'];
    const rHandMat = dynamicLinkMatrices['link_r_hand'];
    if (lHandMat) {
      const lh = new THREE.Vector3(0, -0.09, 0).applyMatrix4(lHandMat);
      liveFrameState.endEffectors.leftHand = [lh.x, lh.y, lh.z];
    }
    if (rHandMat) {
      const rh = new THREE.Vector3(0, -0.09, 0).applyMatrix4(rHandMat);
      liveFrameState.endEffectors.rightHand = [rh.x, rh.y, rh.z];
    }

    const lInContact = lFootContactsRef.current > 0;
    const rInContact = rFootContactsRef.current > 0;

    // Recompute full COM, support polygon convex hull, margin, and single/dual load from live rigid bodies
    liveFrameState.stability = computeStabilityFromLinks(dynamicLinkMatrices, {
      left: lInContact,
      right: rInContact,
    });

    // Compute exact real mechanical kinetic & potential energy + torso fall condition
    const gMag = Math.abs(useSimulationStore.getState().physicsConfig.gravity);
    let ke = 0;
    let pe = 0;
    const massMap = Object.fromEntries(LINK_MASS_SPECS.map((m) => [m.linkId, m.conceptualMassKg]));
    for (const [id, body] of entries) {
      if (!body) continue;
      const m = massMap[id] ?? 1.0;
      const v = body.linvel();
      const vSq = v.x * v.x + v.y * v.y + v.z * v.z;
      const p = body.translation();
      ke += 0.5 * m * vSq;
      pe += m * gMag * Math.max(0, p.y);
    }
    liveFrameState.kineticEnergyJ = ke;
    liveFrameState.potentialEnergyJ = pe;
    const [pitchDeg, , rollDeg] = liveFrameState.stability.bodyOrientationDeg;
    const pelvisY = pelvisRef.current ? pelvisRef.current.translation().y : 0.91;
    liveFrameState.dynamicFallDetected =
      pelvisY < 0.42 || Math.abs(pitchDeg) > 48 || Math.abs(rollDeg) > 48;
  });

  const fric = physicsConfig.friction;
  const rest = physicsConfig.restitution;

  return (
    <group name="aura_dynamic_ragdoll">
      {/* Pelvis */}
      <RigidBody
        ref={pelvisRef}
        position={[0, 0.91, 0]}
        mass={9.0}
        linearDamping={0.4}
        angularDamping={0.8}
        collisionGroups={ROBOT_COLLISION_GROUPS}
        colliders={false}
      >
        <CuboidCollider args={[0.11, 0.055, 0.068]} />
      </RigidBody>

      {/* Torso */}
      <RigidBody
        ref={torsoRef}
        position={[0, 0.985, 0]}
        mass={21.0}
        linearDamping={0.4}
        angularDamping={0.9}
        collisionGroups={ROBOT_COLLISION_GROUPS}
        colliders={false}
      >
        <CuboidCollider args={[0.145, 0.21, 0.09]} position={[0, 0.25, 0]} />
      </RigidBody>

      {/* Head */}
      <RigidBody
        ref={headRef}
        position={[0, 1.475, 0]}
        mass={4.5}
        angularDamping={1.0}
        collisionGroups={ROBOT_COLLISION_GROUPS}
        colliders={false}
      >
        <CuboidCollider args={[0.075, 0.11, 0.085]} position={[0, 0.14, 0]} />
      </RigidBody>

      {/* Left Arm */}
      <RigidBody
        ref={lUpperArmRef}
        position={[0.225, 1.4, 0]}
        mass={3.2}
        angularDamping={1.0}
        collisionGroups={ROBOT_COLLISION_GROUPS}
        colliders={false}
      >
        <CuboidCollider args={[0.04, 0.135, 0.04]} position={[0, -0.145, 0]} />
      </RigidBody>
      <RigidBody
        ref={lForearmRef}
        position={[0.225, 1.105, 0]}
        mass={2.1}
        angularDamping={1.0}
        collisionGroups={ROBOT_COLLISION_GROUPS}
        colliders={false}
      >
        <CuboidCollider args={[0.032, 0.125, 0.032]} position={[0, -0.132, 0]} />
      </RigidBody>
      <RigidBody
        ref={lHandRef}
        position={[0.225, 0.84, 0]}
        mass={0.85}
        angularDamping={1.0}
        collisionGroups={ROBOT_COLLISION_GROUPS}
        colliders={false}
      >
        <CuboidCollider args={[0.02, 0.075, 0.04]} position={[0, -0.075, 0]} />
      </RigidBody>

      {/* Right Arm */}
      <RigidBody
        ref={rUpperArmRef}
        position={[-0.225, 1.4, 0]}
        mass={3.2}
        angularDamping={1.0}
        collisionGroups={ROBOT_COLLISION_GROUPS}
        colliders={false}
      >
        <CuboidCollider args={[0.04, 0.135, 0.04]} position={[0, -0.145, 0]} />
      </RigidBody>
      <RigidBody
        ref={rForearmRef}
        position={[-0.225, 1.105, 0]}
        mass={2.1}
        angularDamping={1.0}
        collisionGroups={ROBOT_COLLISION_GROUPS}
        colliders={false}
      >
        <CuboidCollider args={[0.032, 0.125, 0.032]} position={[0, -0.132, 0]} />
      </RigidBody>
      <RigidBody
        ref={rHandRef}
        position={[-0.225, 0.84, 0]}
        mass={0.85}
        angularDamping={1.0}
        collisionGroups={ROBOT_COLLISION_GROUPS}
        colliders={false}
      >
        <CuboidCollider args={[0.02, 0.075, 0.04]} position={[0, -0.075, 0]} />
      </RigidBody>

      {/* Left Leg */}
      <RigidBody
        ref={lThighRef}
        position={[0.105, 0.9, 0]}
        mass={5.2}
        angularDamping={1.0}
        collisionGroups={ROBOT_COLLISION_GROUPS}
        colliders={false}
      >
        <CuboidCollider args={[0.052, 0.195, 0.055]} position={[0, -0.21, 0]} />
      </RigidBody>
      <RigidBody
        ref={lShinRef}
        position={[0.105, 0.48, 0]}
        mass={3.0}
        angularDamping={1.0}
        collisionGroups={ROBOT_COLLISION_GROUPS}
        colliders={false}
      >
        <CuboidCollider args={[0.045, 0.19, 0.045]} position={[0, -0.2, 0]} />
      </RigidBody>
      <RigidBody
        ref={lFootRef}
        position={[0.105, 0.075, 0]}
        mass={0.9}
        friction={Math.max(0.85, fric)}
        restitution={rest * 0.25}
        angularDamping={1.2}
        collisionGroups={ROBOT_COLLISION_GROUPS}
        colliders={false}
        onCollisionEnter={() => {
          lFootContactsRef.current += 1;
        }}
        onCollisionExit={() => {
          lFootContactsRef.current = Math.max(0, lFootContactsRef.current - 1);
        }}
      >
        <CuboidCollider args={[0.056, 0.0375, 0.11]} position={[0, -0.0375, 0.028]} />
      </RigidBody>

      {/* Right Leg */}
      <RigidBody
        ref={rThighRef}
        position={[-0.105, 0.9, 0]}
        mass={5.2}
        angularDamping={1.0}
        collisionGroups={ROBOT_COLLISION_GROUPS}
        colliders={false}
      >
        <CuboidCollider args={[0.052, 0.195, 0.055]} position={[0, -0.21, 0]} />
      </RigidBody>
      <RigidBody
        ref={rShinRef}
        position={[-0.105, 0.48, 0]}
        mass={3.0}
        angularDamping={1.0}
        collisionGroups={ROBOT_COLLISION_GROUPS}
        colliders={false}
      >
        <CuboidCollider args={[0.045, 0.19, 0.045]} position={[0, -0.2, 0]} />
      </RigidBody>
      <RigidBody
        ref={rFootRef}
        position={[-0.105, 0.075, 0]}
        mass={0.9}
        friction={Math.max(0.85, fric)}
        restitution={rest * 0.25}
        angularDamping={1.2}
        collisionGroups={ROBOT_COLLISION_GROUPS}
        colliders={false}
        onCollisionEnter={() => {
          rFootContactsRef.current += 1;
        }}
        onCollisionExit={() => {
          rFootContactsRef.current = Math.max(0, rFootContactsRef.current - 1);
        }}
      >
        <CuboidCollider args={[0.056, 0.0375, 0.11]} position={[0, -0.0375, 0.028]} />
      </RigidBody>
    </group>
  );
}
