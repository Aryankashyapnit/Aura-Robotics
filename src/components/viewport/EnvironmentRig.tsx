import { ContactShadows, Environment, Grid, Lightformer } from '@react-three/drei';
import type { EnvironmentPreset, QualityPreset } from '@/types/robotics';

interface EnvironmentRigProps {
  preset: EnvironmentPreset;
  quality: QualityPreset;
  showGround: boolean;
  showGrid: boolean;
  showAxes: boolean;
}

const ENV_COLORS: Record<
  EnvironmentPreset,
  {
    bg: string;
    fog: string;
    floor: string;
    gridCell: string;
    gridSection: string;
    ambient: number;
    keyIntensity: number;
    fillIntensity: number;
    rimIntensity: number;
  }
> = {
  dark_studio: {
    bg: '#090B0D',
    fog: '#090B0D',
    floor: '#101419',
    gridCell: '#1C2229',
    gridSection: '#2E3742',
    ambient: 0.45,
    keyIntensity: 2.35,
    fillIntensity: 1.15,
    rimIntensity: 1.85,
  },
  white_lab: {
    bg: '#DCE2EA',
    fog: '#DCE2EA',
    floor: '#EAEFF4',
    gridCell: '#C5CFD9',
    gridSection: '#96A3B2',
    ambient: 0.72,
    keyIntensity: 2.5,
    fillIntensity: 1.25,
    rimIntensity: 1.2,
  },
  warehouse: {
    bg: '#13171C',
    fog: '#13171C',
    floor: '#1D2228',
    gridCell: '#2B323B',
    gridSection: '#46515E',
    ambient: 0.5,
    keyIntensity: 2.1,
    fillIntensity: 1.05,
    rimIntensity: 1.65,
  },
};

export function EnvironmentRig({
  preset,
  quality,
  showGround,
  showGrid,
  showAxes,
}: EnvironmentRigProps) {
  const cfg = ENV_COLORS[preset];
  const shadowMapSize = quality === 'ultra' ? 2048 : quality === 'high' ? 1024 : 512;

  return (
    <>
      <color attach="background" args={[cfg.bg]} />
      <fog attach="fog" args={[cfg.fog, 12, 32]} />

      <ambientLight intensity={cfg.ambient} />
      <hemisphereLight
        args={[
          preset === 'white_lab' ? '#F8FAFC' : '#C9D8EA',
          preset === 'white_lab' ? '#B8C2CC' : '#181D24',
          0.62,
        ]}
      />

      {/* Primary Key Light */}
      <directionalLight
        position={[3.2, 5.2, 3.8]}
        intensity={cfg.keyIntensity}
        color="#FFFDF8"
        castShadow={quality !== 'low'}
        shadow-mapSize-width={shadowMapSize}
        shadow-mapSize-height={shadowMapSize}
        shadow-camera-near={0.5}
        shadow-camera-far={18}
        shadow-camera-left={-3}
        shadow-camera-right={3}
        shadow-camera-top={3}
        shadow-camera-bottom={-3}
        shadow-bias={-0.0003}
      />

      {/* Cool Lateral Fill Light (lifts dark actuator bevels & metallic housings) */}
      <directionalLight
        position={[-4.0, 2.6, 2.2]}
        intensity={cfg.fillIntensity}
        color={preset === 'warehouse' ? '#FFE4C4' : '#C4DCF8'}
      />

      {/* Dual Aerospace Rim Lights carving crisp silhouette highlights */}
      <directionalLight
        position={[-1.8, 3.8, -3.5]}
        intensity={cfg.rimIntensity}
        color="#DCEBFF"
      />
      <directionalLight
        position={[2.0, 3.0, -3.2]}
        intensity={cfg.rimIntensity * 0.7}
        color="#E9F5E3"
      />

      {/* Procedural multi-panel Studio HDRI reflections (zero external network fetches) */}
      <Environment resolution={512} frames={1}>
        <Lightformer
          form="rect"
          intensity={preset === 'white_lab' ? 2.6 : 2.1}
          color="#FFFFFF"
          scale={[7, 2.5, 1]}
          position={[0, 5.5, 1.5]}
          rotation={[Math.PI / 2, 0, 0]}
        />
        <Lightformer
          form="rect"
          intensity={1.8}
          color={preset === 'warehouse' ? '#FFD7A3' : '#D4E6FC'}
          scale={[2.5, 5, 1]}
          position={[-4.5, 2.5, 2.0]}
          rotation={[0, Math.PI / 2.6, 0]}
        />
        <Lightformer
          form="rect"
          intensity={1.5}
          color="#EDF2F7"
          scale={[2.5, 5, 1]}
          position={[4.5, 2.4, 1.5]}
          rotation={[0, -Math.PI / 2.6, 0]}
        />
        <Lightformer
          form="rect"
          intensity={2.2}
          color="#E2F0FF"
          scale={[6, 2.5, 1]}
          position={[0, 3.5, -4.5]}
          rotation={[0.45, 0, 0]}
        />
        <Lightformer
          form="ring"
          intensity={0.6}
          color="#8BA0B8"
          scale={[5, 5, 1]}
          position={[0, -1.5, 0]}
          rotation={[-Math.PI / 2, 0, 0]}
        />
      </Environment>

      {/* Ground surface + calibration plinth ring */}
      {showGround && (
        <group>
          <mesh rotation={[-Math.PI / 2, 0, 0]} position={[0, -0.001, 0]} receiveShadow>
            <circleGeometry args={[18, 64]} />
            <meshStandardMaterial
              color={cfg.floor}
              roughness={preset === 'white_lab' ? 0.55 : 0.72}
              metalness={0.12}
            />
          </mesh>
          <mesh rotation={[-Math.PI / 2, 0, 0]} position={[0, 0.0015, 0]}>
            <ringGeometry args={[0.68, 0.71, 64]} />
            <meshBasicMaterial color={preset === 'white_lab' ? '#64748B' : '#2D3744'} />
          </mesh>
          <mesh rotation={[-Math.PI / 2, 0, 0]} position={[0, 0.0018, 0]}>
            <ringGeometry args={[0.74, 0.748, 64]} />
            <meshBasicMaterial color="#76E34D" transparent opacity={0.38} />
          </mesh>
        </group>
      )}

      {showGround && quality !== 'low' && (
        <ContactShadows
          position={[0, 0.002, 0]}
          frames={1}
          opacity={preset === 'white_lab' ? 0.36 : 0.58}
          scale={7}
          blur={1.7}
          far={2.4}
          resolution={quality === 'ultra' ? 512 : 256}
        />
      )}

      {/* Metric engineering grid */}
      {showGrid && (
        <Grid
          position={[0, 0.003, 0]}
          args={[16, 16]}
          cellSize={0.25}
          cellThickness={0.6}
          cellColor={cfg.gridCell}
          sectionSize={1.0}
          sectionThickness={1.2}
          sectionColor={cfg.gridSection}
          fadeDistance={16}
          fadeStrength={1.2}
        />
      )}

      {/* Warehouse architecture props */}
      {preset === 'warehouse' && (
        <group name="warehouse_gantry">
          {[-2.8, 2.8].map((x) =>
            [-2.5, 2.5].map((z) => (
              <mesh key={`${x}_${z}`} position={[x, 1.8, z]} castShadow receiveShadow>
                <boxGeometry args={[0.14, 3.6, 0.14]} />
                <meshStandardMaterial color="#272D35" roughness={0.6} metalness={0.7} />
              </mesh>
            )),
          )}
          {[-2.5, 2.5].map((z) => (
            <mesh key={`beam_${z}`} position={[0, 3.55, z]} receiveShadow>
              <boxGeometry args={[5.8, 0.14, 0.14]} />
              <meshStandardMaterial color="#353D47" roughness={0.55} metalness={0.75} />
            </mesh>
          ))}
          <mesh position={[0, 0.005, 0]} rotation={[-Math.PI / 2, 0, 0]}>
            <ringGeometry args={[1.45, 1.5, 48]} />
            <meshBasicMaterial color="#F5B942" transparent opacity={0.45} />
          </mesh>
        </group>
      )}

      {/* World Coordinate Axes (X=Red, Y=Green, Z=Blue) */}
      {showAxes && <axesHelper args={[0.85]} />}
    </>
  );
}
