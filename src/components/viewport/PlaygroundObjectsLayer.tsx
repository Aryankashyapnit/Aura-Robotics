import { useEffect, useRef } from 'react';
import { useFrame } from '@react-three/fiber';
import { CuboidCollider, RigidBody, useRapier, type RapierRigidBody } from '@react-three/rapier';
import * as THREE from 'three';
import type { PlaygroundObject } from '@/types/robotics';
import { useSimulationStore } from '@/stores/useSimulationStore';
import { useUiStore } from '@/stores/useUiStore';
import {
  liveFrameState,
  liveGraspConstraint,
  liveObjectPositions,
  liveObjectQuaternions,
} from '@/robotics/model/liveFrameState';

function PlaygroundItem({ obj }: { obj: PlaygroundObject }) {
  const { rapier } = useRapier();
  const globalFriction = useSimulationStore((s) => s.physicsConfig.friction);
  const globalRestitution = useSimulationStore((s) => s.physicsConfig.restitution);
  const bodyRef = useRef<RapierRigidBody>(null);
  const wasGraspedRef = useRef(false);

  const friction = obj.isStatic ? globalFriction : Math.max(0.02, obj.friction * (globalFriction / 0.85));
  const restitution = obj.isStatic
    ? globalRestitution * 0.5
    : Math.min(0.98, Math.max(0, obj.restitution + (globalRestitution - 0.2) * 0.6));

  useEffect(() => {
    liveObjectPositions[obj.id] = [...obj.position];
    const q = new THREE.Quaternion().setFromEuler(new THREE.Euler(...obj.rotation));
    liveObjectQuaternions[obj.id] = [q.x, q.y, q.z, q.w];
    return () => {
      delete liveObjectPositions[obj.id];
      delete liveObjectQuaternions[obj.id];
    };
  }, [obj.id, obj.position, obj.rotation]);

  useEffect(() => {
    const body = bodyRef.current;
    if (!body) return;
    const count = body.numColliders();
    for (let i = 0; i < count; i++) {
      const col = body.collider(i);
      col.setFriction(friction);
      col.setRestitution(restitution);
    }
  }, [friction, restitution]);

  useFrame(() => {
    const body = bodyRef.current;
    if (!body || obj.isStatic) return;

    const isGrasped = liveGraspConstraint.active && liveGraspConstraint.objectId === obj.id;
    if (isGrasped) {
      if (!wasGraspedRef.current) {
        body.setBodyType(rapier.RigidBodyType.KinematicPositionBased, true);
        wasGraspedRef.current = true;
      }
      const ee =
        liveGraspConstraint.arm === 'left'
          ? liveFrameState.endEffectors.leftHand
          : liveFrameState.endEffectors.rightHand;
      const off = liveGraspConstraint.localOffset;
      const nx = ee[0] + off[0];
      const ny = ee[1] + off[1];
      const nz = ee[2] + off[2];
      body.setNextKinematicTranslation({ x: nx, y: ny, z: nz });
      liveObjectPositions[obj.id] = [nx, ny, nz];
      const r = body.rotation();
      liveObjectQuaternions[obj.id] = [r.x, r.y, r.z, r.w];
      return;
    }

    if (wasGraspedRef.current) {
      body.setBodyType(rapier.RigidBodyType.Dynamic, true);
      body.setLinvel({ x: 0, y: -0.04, z: 0 }, true);
      body.setAngvel({ x: 0, y: 0, z: 0 }, true);
      wasGraspedRef.current = false;
    }

    const t = body.translation();
    const r = body.rotation();
    liveObjectPositions[obj.id] = [t.x, t.y, t.z];
    liveObjectQuaternions[obj.id] = [r.x, r.y, r.z, r.w];
  });

  if (obj.type === 'table') {
    const [w, h, d] = obj.scale;
    const legH = Math.max(0.08, h - 0.05);
    return (
      <RigidBody
        ref={bodyRef}
        type="fixed"
        position={obj.position}
        rotation={obj.rotation}
        friction={friction}
        restitution={restitution}
        colliders={false}
      >
        <CuboidCollider args={[w * 0.5, 0.025, d * 0.5]} position={[0, h * 0.5 - 0.025, 0]} />
        {[-1, 1].map((lx) =>
          [-1, 1].map((lz) => (
            <CuboidCollider
              key={`col_${lx}_${lz}`}
              args={[0.0225, legH * 0.5, 0.0225]}
              position={[lx * (w * 0.44), -0.025, lz * (d * 0.4)]}
            />
          )),
        )}
        <group>
          {/* Tabletop */}
          <mesh position={[0, h * 0.5 - 0.025, 0]} castShadow receiveShadow>
            <boxGeometry args={[w, 0.05, d]} />
            <meshStandardMaterial color={obj.color} roughness={0.45} metalness={0.35} />
          </mesh>
          {/* Four industrial table legs (with matching open under-table clearance) */}
          {[-1, 1].map((lx) =>
            [-1, 1].map((lz) => (
              <mesh
                key={`${lx}_${lz}`}
                position={[lx * (w * 0.44), -0.025, lz * (d * 0.40)]}
                castShadow
                receiveShadow
              >
                <boxGeometry args={[0.045, legH, 0.045]} />
                <meshStandardMaterial color="#181C21" roughness={0.5} metalness={0.7} />
              </mesh>
            )),
          )}
        </group>
      </RigidBody>
    );
  }

  if (obj.type === 'chair') {
    const [w, h, d] = obj.scale;
    const seatThick = 0.045;
    const legH = Math.max(0.1, h - seatThick);
    return (
      <RigidBody
        ref={bodyRef}
        type={obj.isStatic ? 'fixed' : 'dynamic'}
        position={obj.position}
        rotation={obj.rotation}
        mass={obj.massKg}
        friction={friction}
        restitution={restitution}
        colliders={false}
      >
        <CuboidCollider args={[w * 0.5, seatThick * 0.5, d * 0.5]} position={[0, h * 0.5 - seatThick * 0.5, 0]} />
        {[-1, 1].map((lx) =>
          [-1, 1].map((lz) => (
            <CuboidCollider
              key={`cleg_${lx}_${lz}`}
              args={[0.02, legH * 0.5, 0.02]}
              position={[lx * (w * 0.42), -seatThick * 0.5, lz * (d * 0.4)]}
            />
          )),
        )}
        <group>
          <mesh position={[0, h * 0.5 - seatThick * 0.5, 0]} castShadow receiveShadow>
            <boxGeometry args={[w, seatThick, d]} />
            <meshStandardMaterial color={obj.color} roughness={0.58} metalness={0.25} />
          </mesh>
          {/* Accent seat trim rail */}
          <mesh position={[0, h * 0.5 - seatThick - 0.012, 0]} castShadow receiveShadow>
            <boxGeometry args={[w * 0.94, 0.024, d * 0.90]} />
            <meshStandardMaterial color="#15191E" roughness={0.45} metalness={0.75} />
          </mesh>
          {[-1, 1].map((lx) =>
            [-1, 1].map((lz) => (
              <mesh
                key={`${lx}_${lz}`}
                position={[lx * (w * 0.42), -seatThick * 0.5, lz * (d * 0.4)]}
                castShadow
                receiveShadow
              >
                <boxGeometry args={[0.04, legH, 0.04]} />
                <meshStandardMaterial color="#181C21" roughness={0.45} metalness={0.75} />
              </mesh>
            )),
          )}
        </group>
      </RigidBody>
    );
  }

  if (obj.type === 'container') {
    const [w, h, d] = obj.scale;
    const wall = 0.012;
    const floorH = 0.012;
    const halfH = h * 0.5;
    return (
      <RigidBody
        ref={bodyRef}
        type={obj.isStatic ? 'fixed' : 'dynamic'}
        position={obj.position}
        rotation={obj.rotation}
        mass={obj.massKg}
        friction={friction}
        restitution={0.05}
        colliders={false}
      >
        {/* Hollow 5-sided composite tote collider so picked objects settle INSIDE the bin */}
        <CuboidCollider args={[w * 0.5, floorH * 0.5, d * 0.5]} position={[0, -halfH + floorH * 0.5, 0]} />
        <CuboidCollider args={[w * 0.5, halfH, wall * 0.5]} position={[0, 0, d * 0.5 - wall * 0.5]} />
        <CuboidCollider args={[w * 0.5, halfH, wall * 0.5]} position={[0, 0, -d * 0.5 + wall * 0.5]} />
        <CuboidCollider args={[wall * 0.5, halfH, d * 0.5]} position={[w * 0.5 - wall * 0.5, 0, 0]} />
        <CuboidCollider args={[wall * 0.5, halfH, d * 0.5]} position={[-w * 0.5 + wall * 0.5, 0, 0]} />
        <group>
          <mesh position={[0, -halfH + floorH * 0.5, 0]} castShadow receiveShadow>
            <boxGeometry args={[w, floorH, d]} />
            <meshStandardMaterial color="#14181D" roughness={0.6} metalness={0.3} />
          </mesh>
          <mesh position={[0, 0, d * 0.5 - wall * 0.5]} castShadow receiveShadow>
            <boxGeometry args={[w, h, wall]} />
            <meshStandardMaterial color={obj.color} roughness={0.42} metalness={0.35} />
          </mesh>
          <mesh position={[0, 0, -d * 0.5 + wall * 0.5]} castShadow receiveShadow>
            <boxGeometry args={[w, h, wall]} />
            <meshStandardMaterial color={obj.color} roughness={0.42} metalness={0.35} />
          </mesh>
          <mesh position={[w * 0.5 - wall * 0.5, 0, 0]} castShadow receiveShadow>
            <boxGeometry args={[wall, h, d - wall * 2]} />
            <meshStandardMaterial color={obj.color} roughness={0.42} metalness={0.35} />
          </mesh>
          <mesh position={[-w * 0.5 + wall * 0.5, 0, 0]} castShadow receiveShadow>
            <boxGeometry args={[wall, h, d - wall * 2]} />
            <meshStandardMaterial color={obj.color} roughness={0.42} metalness={0.35} />
          </mesh>
          {/* Green drop-zone rim stripe */}
          <mesh position={[0, halfH + 0.002, d * 0.5 - wall * 0.5]}>
            <boxGeometry args={[w * 0.9, 0.004, wall * 0.8]} />
            <meshBasicMaterial color="#76E34D" />
          </mesh>
        </group>
      </RigidBody>
    );
  }

  if (obj.type === 'sphere') {
    const r = obj.scale[0] * 0.5;
    return (
      <RigidBody
        key={`mass_${obj.massKg}`}
        ref={bodyRef}
        type={obj.isStatic ? 'fixed' : 'dynamic'}
        position={obj.position}
        rotation={obj.rotation}
        mass={obj.massKg}
        friction={friction}
        restitution={restitution}
        colliders="ball"
      >
        <mesh castShadow receiveShadow>
          <sphereGeometry args={[r, 24, 18]} />
          <meshStandardMaterial color={obj.color} roughness={0.32} metalness={0.2} />
        </mesh>
      </RigidBody>
    );
  }

  return (
    <RigidBody
      key={`mass_${obj.massKg}`}
      ref={bodyRef}
      type={obj.isStatic ? 'fixed' : 'dynamic'}
      position={obj.position}
      rotation={obj.rotation}
      mass={obj.massKg}
      friction={friction}
      restitution={restitution}
      colliders="cuboid"
    >
      <mesh castShadow receiveShadow>
        <boxGeometry args={obj.scale} />
        <meshStandardMaterial color={obj.color} roughness={0.4} metalness={0.25} />
      </mesh>
    </RigidBody>
  );
}

export function PlaygroundObjectsLayer() {
  const playgroundObjects = useSimulationStore((s) => s.playgroundObjects);
  const simulationMode = useSimulationStore((s) => s.simulationMode);
  const physicsResetNonce = useSimulationStore((s) => s.physicsResetNonce);
  const globalFriction = useSimulationStore((s) => s.physicsConfig.friction);
  const globalRestitution = useSimulationStore((s) => s.physicsConfig.restitution);
  const environment = useUiStore((s) => s.environment);

  const floorBodyRef = useRef<RapierRigidBody>(null);
  const lHandBodyRef = useRef<RapierRigidBody>(null);
  const rHandBodyRef = useRef<RapierRigidBody>(null);

  useEffect(() => {
    const floor = floorBodyRef.current;
    if (!floor) return;
    const count = floor.numColliders();
    for (let i = 0; i < count; i++) {
      const col = floor.collider(i);
      col.setFriction(globalFriction);
      col.setRestitution(globalRestitution * 0.5);
    }
  }, [globalFriction, globalRestitution]);

  // In Kinematic Mode, drive kinematic hand colliders so robot hands push playground objects
  // while temporarily disabling sensor collision on an actively grasping hand
  useFrame(() => {
    if (simulationMode !== 'kinematic') return;
    const ee = liveFrameState.endEffectors;
    if (lHandBodyRef.current) {
      if (lHandBodyRef.current.numColliders() > 0) {
        lHandBodyRef.current
          .collider(0)
          .setSensor(liveGraspConstraint.active && liveGraspConstraint.arm === 'left');
      }
      lHandBodyRef.current.setNextKinematicTranslation({
        x: ee.leftHand[0],
        y: ee.leftHand[1],
        z: ee.leftHand[2],
      });
    }
    if (rHandBodyRef.current) {
      if (rHandBodyRef.current.numColliders() > 0) {
        rHandBodyRef.current
          .collider(0)
          .setSensor(liveGraspConstraint.active && liveGraspConstraint.arm === 'right');
      }
      rHandBodyRef.current.setNextKinematicTranslation({
        x: ee.rightHand[0],
        y: ee.rightHand[1],
        z: ee.rightHand[2],
      });
    }
  });

  return (
    <group key={`pg_${physicsResetNonce}`} name="physics_playground">
      {/* Static physics ground floor */}
      <RigidBody
        ref={floorBodyRef}
        type="fixed"
        friction={globalFriction}
        restitution={globalRestitution * 0.5}
      >
        <CuboidCollider args={[12, 0.25, 12]} position={[0, -0.25, 0]} />
      </RigidBody>

      {/* Kinematic hand spheres so kinematic reaches physically interact with cubes/spheres */}
      {simulationMode === 'kinematic' && (
        <>
          <RigidBody ref={lHandBodyRef} type="kinematicPosition" colliders="ball">
            <mesh visible={false}>
              <sphereGeometry args={[0.055, 8, 8]} />
            </mesh>
          </RigidBody>
          <RigidBody ref={rHandBodyRef} type="kinematicPosition" colliders="ball">
            <mesh visible={false}>
              <sphereGeometry args={[0.055, 8, 8]} />
            </mesh>
          </RigidBody>
        </>
      )}

      {playgroundObjects.map((obj) => (
        <PlaygroundItem key={obj.id} obj={obj} />
      ))}

      {/* Facility Static Architecture Colliders (non-destructive on environment switch) */}
      {(environment === 'white_lab' || environment === 'warehouse') && (
        <RigidBody
          type="fixed"
          position={environment === 'white_lab' ? [1.38, 0, -0.98] : [1.45, 0, -1.15]}
          rotation={[0, -0.55, 0]}
          colliders={false}
        >
          <CuboidCollider args={[0.31, 0.025, 0.28]} position={[0, 0.025, 0.14]} />
          <CuboidCollider args={[0.21, 0.62, 0.11]} position={[0, 0.62, -0.14]} />
        </RigidBody>
      )}
      {environment === 'white_lab' && (
        <RigidBody type="fixed" position={[-1.78, 0.95, -0.15]} rotation={[0, Math.PI * 0.35, 0]} colliders={false}>
          <CuboidCollider args={[0.7, 0.95, 0.28]} />
        </RigidBody>
      )}
      {environment === 'warehouse' && (
        <>
          <RigidBody type="fixed" position={[-1.95, 0.95, -0.55]} rotation={[0, Math.PI * 0.42, 0]} colliders={false}>
            <CuboidCollider args={[0.7, 0.95, 0.28]} />
          </RigidBody>
          <RigidBody type="fixed" position={[-1.95, 0.95, 1.05]} rotation={[0, Math.PI * 0.42, 0]} colliders={false}>
            <CuboidCollider args={[0.7, 0.95, 0.28]} />
          </RigidBody>
        </>
      )}
    </group>
  );
}
