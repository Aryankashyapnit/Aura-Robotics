import { useMemo } from 'react';
import { Line } from '@react-three/drei';
import { useSteppingStore } from '@/robotics/kinematics/steppingController';

export function NavigationPathOverlay() {
  const phase = useSteppingStore((s) => s.phase);
  const currentX = useSteppingStore((s) => s.currentX);
  const currentZ = useSteppingStore((s) => s.currentZ);
  const targetX = useSteppingStore((s) => s.targetX);
  const targetZ = useSteppingStore((s) => s.targetZ);
  const waypointQueue = useSteppingStore((s) => s.waypointQueue);

  const points = useMemo(() => {
    if (phase !== 'stepping' && phase !== 'turning') return null;
    const pts: [number, number, number][] = [
      [currentX, 0.014, currentZ],
      [targetX, 0.014, targetZ],
      ...waypointQueue.map((w): [number, number, number] => [w.x, 0.014, w.z]),
    ];
    return pts.length >= 2 ? pts : null;
  }, [phase, currentX, currentZ, targetX, targetZ, waypointQueue]);

  if (!points) return null;
  const end = points[points.length - 1]!;

  return (
    <group name="navigation_path_overlay">
      <Line points={points} color="#76E34D" lineWidth={2} dashed dashSize={0.08} gapSize={0.05} />
      <mesh rotation={[-Math.PI / 2, 0, 0]} position={[end[0], 0.012, end[2]]}>
        <ringGeometry args={[0.14, 0.18, 24]} />
        <meshBasicMaterial color="#76E34D" transparent opacity={0.85} />
      </mesh>
    </group>
  );
}
