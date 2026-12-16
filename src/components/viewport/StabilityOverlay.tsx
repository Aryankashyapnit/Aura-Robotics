import { useMemo, useRef } from 'react';
import { useFrame } from '@react-three/fiber';
import * as THREE from 'three';
import { liveFrameState } from '@/robotics/model/liveFrameState';

export function StabilityOverlay({ visible }: { visible: boolean }) {
  const comSphereRef = useRef<THREE.Mesh>(null);
  const comProjRef = useRef<THREE.Mesh>(null);
  const plumbLineRef = useRef<THREE.Mesh>(null);
  const leftFootRef = useRef<THREE.Mesh>(null);
  const rightFootRef = useRef<THREE.Mesh>(null);
  const hullLineRef = useRef<THREE.Line>(null);

  const hullObject = useMemo(() => {
    const geom = new THREE.BufferGeometry();
    geom.setAttribute('position', new THREE.Float32BufferAttribute(new Float32Array(12 * 3), 3));
    const mat = new THREE.LineBasicMaterial({ color: '#76E34D' });
    return new THREE.Line(geom, mat);
  }, []);

  useFrame(() => {
    if (!visible) return;
    const st = liveFrameState.stability;
    const [cx, cy, cz] = st.comWorld;
    const [px, pz] = st.comGroundProjection;

    if (comSphereRef.current) {
      comSphereRef.current.position.set(cx, cy, cz);
    }
    if (comProjRef.current) {
      comProjRef.current.position.set(px, 0.008, pz);
      const mat = comProjRef.current.material as THREE.MeshBasicMaterial;
      mat.color.set(st.isStaticallyStable ? '#76E34D' : '#EF5350');
    }
    if (plumbLineRef.current) {
      const h = Math.max(0.01, cy);
      plumbLineRef.current.position.set(cx, h * 0.5, cz);
      plumbLineRef.current.scale.set(1, h, 1);
    }

    const lPt = st.contactPoints.find((c) => c.foot === 'left');
    const rPt = st.contactPoints.find((c) => c.foot === 'right');

    if (leftFootRef.current && lPt) {
      leftFootRef.current.position.set(lPt.position[0], 0.006, lPt.position[2]);
      (leftFootRef.current.material as THREE.MeshBasicMaterial).color.set(
        lPt.inContact ? '#76E34D' : '#F5B942',
      );
    }
    if (rightFootRef.current && rPt) {
      rightFootRef.current.position.set(rPt.position[0], 0.006, rPt.position[2]);
      (rightFootRef.current.material as THREE.MeshBasicMaterial).color.set(
        rPt.inContact ? '#76E34D' : '#F5B942',
      );
    }

    const line = hullLineRef.current;
    const hull = st.supportPolygon;
    if (line) {
      if (hull.length >= 3) {
        line.visible = true;
        const pts: number[] = [];
        for (const [x, z] of hull) {
          pts.push(x, 0.006, z);
        }
        pts.push(hull[0]![0], 0.006, hull[0]![1]);
        line.geometry.setAttribute('position', new THREE.Float32BufferAttribute(pts, 3));
        line.geometry.computeBoundingSphere();
        (line.material as THREE.LineBasicMaterial).color.set(
          st.isStaticallyStable ? '#76E34D' : '#EF5350',
        );
      } else {
        line.visible = false;
      }
    }
  });

  if (!visible) return null;

  return (
    <group name="stability_overlay">
      {/* Center of Mass 3D sphere */}
      <mesh ref={comSphereRef}>
        <sphereGeometry args={[0.036, 16, 16]} />
        <meshBasicMaterial color="#F5B942" />
      </mesh>

      {/* Vertical plumb line */}
      <mesh ref={plumbLineRef}>
        <cylinderGeometry args={[0.003, 0.003, 1, 8]} />
        <meshBasicMaterial color="#F5B942" transparent opacity={0.65} />
      </mesh>

      {/* Ground projection disc */}
      <mesh ref={comProjRef} rotation={[-Math.PI / 2, 0, 0]}>
        <circleGeometry args={[0.032, 20]} />
        <meshBasicMaterial color="#76E34D" />
      </mesh>

      {/* Foot contact discs */}
      <mesh ref={leftFootRef} rotation={[-Math.PI / 2, 0, 0]}>
        <ringGeometry args={[0.035, 0.048, 24]} />
        <meshBasicMaterial color="#76E34D" />
      </mesh>
      <mesh ref={rightFootRef} rotation={[-Math.PI / 2, 0, 0]}>
        <ringGeometry args={[0.035, 0.048, 24]} />
        <meshBasicMaterial color="#76E34D" />
      </mesh>

      {/* Live dynamic convex hull support polygon */}
      <primitive ref={hullLineRef} object={hullObject} />
    </group>
  );
}
