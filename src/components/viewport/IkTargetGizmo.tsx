import { useEffect, useRef } from 'react';
import { TransformControls } from '@react-three/drei';
import * as THREE from 'three';
import { useRobotStore } from '@/stores/useRobotStore';
import { solveArmInverseKinematics } from '@/robotics/kinematics/kinematics';
import { liveFrameState } from '@/robotics/model/liveFrameState';

export function IkTargetGizmo() {
  const ik = useRobotStore((s) => s.ik);
  const setIkConfig = useRobotStore((s) => s.setIkConfig);
  const setPose = useRobotStore((s) => s.setPose);

  const targetMeshRef = useRef<THREE.Mesh>(null!);
  const isDraggingRef = useRef(false);

  useEffect(() => {
    if (!targetMeshRef.current || isDraggingRef.current) return;
    targetMeshRef.current.position.set(...ik.target);
  }, [ik.target, ik.enabled]);

  if (!ik.enabled) return null;

  const handleDragChange = () => {
    if (!targetMeshRef.current) return;
    const p = targetMeshRef.current.position;
    const clampedY = Math.max(0.05, p.y);
    if (p.y < 0.05) p.y = clampedY;

    const nextTarget: [number, number, number] = [
      Number(p.x.toFixed(3)),
      Number(clampedY.toFixed(3)),
      Number(p.z.toFixed(3)),
    ];
    const currentPose = useRobotStore.getState().targetAngles;
    const res = solveArmInverseKinematics({
      arm: ik.arm,
      target: nextTarget,
      initialPose: currentPose,
      rootPosition: liveFrameState.rootPosition,
      includeWaist: ik.includeWaist,
      damping: ik.damping,
      maxIterations: 48,
    });
    setPose(res.pose);
    setIkConfig({
      target: nextTarget,
      lastErrorMeters: res.errorMeters,
      converged: res.converged,
    });
  };

  return (
    <>
      <mesh ref={targetMeshRef} position={ik.target}>
        <sphereGeometry args={[0.03, 18, 18]} />
        <meshStandardMaterial
          color={ik.converged ? '#76E34D' : '#F5B942'}
          emissive={ik.converged ? '#76E34D' : '#F5B942'}
          emissiveIntensity={0.65}
          roughness={0.2}
        />
      </mesh>
      <TransformControls
        object={targetMeshRef}
        mode="translate"
        size={0.55}
        onMouseDown={() => {
          isDraggingRef.current = true;
        }}
        onMouseUp={() => {
          isDraggingRef.current = false;
        }}
        onObjectChange={handleDragChange}
      />
    </>
  );
}
