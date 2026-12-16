import { useEffect, useRef } from 'react';
import { useFrame } from '@react-three/fiber';
import { CuboidCollider, RigidBody, type RapierRigidBody } from '@react-three/rapier';
import type { PlaygroundObject } from '@/types/robotics';
import { useSimulationStore } from '@/stores/useSimulationStore';
import { liveFrameState, liveObjectPositions } from '@/robotics/model/liveFrameState';

function PlaygroundItem({ obj }: { obj: PlaygroundObject }) {
  const globalFriction = useSimulationStore((s) => s.physicsConfig.friction);
  const globalRestitution = useSimulationStore((s) => s.physicsConfig.restitution);
  const bodyRef = useRef<RapierRigidBody>(null);

  const friction = obj.isStatic ? globalFriction : Math.max(0.02, obj.friction * (globalFriction / 0.85));
  const restitution = obj.isStatic
    ? globalRestitution * 0.5
    : Math.min(0.98, Math.max(0, obj.restitution + (globalRestitution - 0.2) * 0.6));

  useEffect(() => {
    liveObjectPositions[obj.id] = [...obj.position];
    return () => {
      delete liveObjectPositions[obj.id];
    };
  }, [obj.id, obj.position]);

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
    if (!bodyRef.current || obj.isStatic) return;
    const t = bodyRef.current.translation();
    liveObjectPositions[obj.id] = [t.x, t.y, t.z];
  });

  if (obj.type === 'table') {
    const [w, h, d] = obj.scale;
    return (
      <RigidBody
        ref={bodyRef}
        type="fixed"
        position={obj.position}
        rotation={obj.rotation}
        friction={friction}
        restitution={restitution}
        colliders="cuboid"
      >
        <group>
          {/* Tabletop */}
          <mesh position={[0, h * 0.5 - 0.025, 0]} castShadow receiveShadow>
            <boxGeometry args={[w, 0.05, d]} />
            <meshStandardMaterial color={obj.color} roughness={0.45} metalness={0.35} />
          </mesh>
          {/* Four industrial table legs */}
          {[-1, 1].map((lx) =>
            [-1, 1].map((lz) => (
              <mesh
                key={`${lx}_${lz}`}
                position={[lx * (w * 0.44), -0.025, lz * (d * 0.40)]}
                castShadow
                receiveShadow
              >
                <boxGeometry args={[0.045, h - 0.05, 0.045]} />
                <meshStandardMaterial color="#181C21" roughness={0.5} metalness={0.7} />
              </mesh>
            )),
          )}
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
  useFrame(() => {
    if (simulationMode !== 'kinematic') return;
    const ee = liveFrameState.endEffectors;
    if (lHandBodyRef.current) {
      lHandBodyRef.current.setNextKinematicTranslation({
        x: ee.leftHand[0],
        y: ee.leftHand[1],
        z: ee.leftHand[2],
      });
    }
    if (rHandBodyRef.current) {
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
    </group>
  );
}
