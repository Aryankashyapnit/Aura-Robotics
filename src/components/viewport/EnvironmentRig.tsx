import { useMemo } from 'react';
import { ContactShadows, Environment, Grid, Lightformer } from '@react-three/drei';
import { getAuraProceduralPbrMaps } from '@/robotics/model/pbrTextures';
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
    floor: '#11151B',
    gridCell: '#1C2229',
    gridSection: '#2E3742',
    ambient: 0.42,
    keyIntensity: 2.45,
    fillIntensity: 1.2,
    rimIntensity: 1.9,
  },
  white_lab: {
    bg: '#D8E0E9',
    fog: '#D8E0E9',
    floor: '#E6ECF2',
    gridCell: '#C3CDD8',
    gridSection: '#91A0B0',
    ambient: 0.72,
    keyIntensity: 2.55,
    fillIntensity: 1.3,
    rimIntensity: 1.3,
  },
  warehouse: {
    bg: '#12161B',
    fog: '#12161B',
    floor: '#1C2127',
    gridCell: '#2A313A',
    gridSection: '#46515E',
    ambient: 0.48,
    keyIntensity: 2.2,
    fillIntensity: 1.1,
    rimIntensity: 1.75,
  },
};

function ChargingStationDock({ position }: { position: [number, number, number] }) {
  return (
    <group name="facility_charging_station" position={position} rotation={[0, -0.55, 0]}>
      {/* Base induction pad */}
      <mesh position={[0, 0.025, 0.14]} receiveShadow castShadow>
        <boxGeometry args={[0.62, 0.05, 0.56]} />
        <meshStandardMaterial color="#181D24" roughness={0.55} metalness={0.65} />
      </mesh>
      {/* Vertical charging tower pylon */}
      <mesh position={[0, 0.62, -0.14]} castShadow receiveShadow>
        <boxGeometry args={[0.38, 1.24, 0.16]} />
        <meshStandardMaterial color="#252C34" roughness={0.42} metalness={0.55} />
      </mesh>
      {/* Side armor cowlings */}
      {[-1, 1].map((sx) => (
        <mesh key={sx} position={[sx * 0.21, 0.56, -0.11]} castShadow receiveShadow>
          <boxGeometry args={[0.04, 1.12, 0.22]} />
          <meshStandardMaterial color="#D8DEE6" roughness={0.28} metalness={0.25} />
        </mesh>
      ))}
      {/* Green ready indicator bar & dock pins */}
      <mesh position={[0, 1.14, -0.055]}>
        <boxGeometry args={[0.24, 0.018, 0.015]} />
        <meshBasicMaterial color="#76E34D" />
      </mesh>
      <mesh position={[0, 0.053, 0.16]}>
        <boxGeometry args={[0.36, 0.008, 0.30]} />
        <meshStandardMaterial color="#2C3540" roughness={0.35} metalness={0.8} />
      </mesh>
    </group>
  );
}

function StorageRackUnit({ position, rotationY = 0 }: { position: [number, number, number]; rotationY?: number }) {
  return (
    <group name="facility_storage_rack" position={position} rotation={[0, rotationY, 0]}>
      {[-0.65, 0.65].map((rx) =>
        [-0.24, 0.24].map((rz) => (
          <mesh key={`${rx}_${rz}`} position={[rx, 0.95, rz]} castShadow receiveShadow>
            <boxGeometry args={[0.055, 1.90, 0.055]} />
            <meshStandardMaterial color="#222830" roughness={0.5} metalness={0.78} />
          </mesh>
        )),
      )}
      {[0.25, 0.92, 1.58].map((y, idx) => (
        <group key={y}>
          <mesh position={[0, y, 0]} castShadow receiveShadow>
            <boxGeometry args={[1.38, 0.04, 0.54]} />
            <meshStandardMaterial color="#313944" roughness={0.52} metalness={0.62} />
          </mesh>
          {/* Tote crates seated on shelves */}
          {idx < 2 && (
            <>
              <mesh position={[-0.36, y + 0.14, 0]} castShadow receiveShadow>
                <boxGeometry args={[0.36, 0.24, 0.36]} />
                <meshStandardMaterial color={idx === 0 ? '#27313D' : '#3A4654'} roughness={0.48} metalness={0.25} />
              </mesh>
              <mesh position={[0.32, y + 0.12, 0]} castShadow receiveShadow>
                <boxGeometry args={[0.42, 0.20, 0.34]} />
                <meshStandardMaterial color="#1F262E" roughness={0.45} metalness={0.35} />
              </mesh>
            </>
          )}
        </group>
      ))}
    </group>
  );
}

function CalibrationMarkerStand({ position }: { position: [number, number, number] }) {
  return (
    <group name="facility_calibration_marker" position={position} rotation={[0, -0.65, 0]}>
      <mesh position={[0, 0.02, 0]} receiveShadow>
        <cylinderGeometry args={[0.14, 0.16, 0.04, 24]} />
        <meshStandardMaterial color="#242A32" roughness={0.45} metalness={0.75} />
      </mesh>
      <mesh position={[0, 0.55, 0]} castShadow>
        <cylinderGeometry args={[0.018, 0.018, 1.06, 16]} />
        <meshStandardMaterial color="#8A95A5" roughness={0.25} metalness={0.9} />
      </mesh>
      {/* Fiducial 2x2 black/white optical checkerboard board */}
      <group position={[0, 1.08, 0.02]}>
        <mesh castShadow>
          <boxGeometry args={[0.26, 0.26, 0.016]} />
          <meshStandardMaterial color="#E5E9EF" roughness={0.35} />
        </mesh>
        {(
          [
            [-0.055, 0.055],
            [0.055, -0.055],
          ] as [number, number][]
        ).map(([x, y], i) => (
          <mesh key={i} position={[x, y, 0.009]}>
            <planeGeometry args={[0.105, 0.105]} />
            <meshBasicMaterial color="#090B0D" />
          </mesh>
        ))}
      </group>
    </group>
  );
}

export function EnvironmentRig({
  preset,
  quality,
  showGround,
  showGrid,
  showAxes,
}: EnvironmentRigProps) {
  const cfg = ENV_COLORS[preset];
  const shadowMapSize = quality === 'ultra' ? 2048 : quality === 'high' ? 1024 : 512;
  const pbrMaps = useMemo(() => getAuraProceduralPbrMaps(), []);

  return (
    <>
      <color attach="background" args={[cfg.bg]} />
      <fog attach="fog" args={[cfg.fog, 14, 34]} />

      <ambientLight intensity={cfg.ambient} />
      <hemisphereLight
        args={[
          preset === 'white_lab' ? '#F8FAFC' : '#C9D8EA',
          preset === 'white_lab' ? '#B8C2CC' : '#181D24',
          0.65,
        ]}
      />

      {/* Primary Key Light with PCFSoft shadows */}
      <directionalLight
        position={[3.4, 5.4, 3.8]}
        intensity={cfg.keyIntensity}
        color="#FFFDF8"
        castShadow={quality !== 'low'}
        shadow-mapSize-width={shadowMapSize}
        shadow-mapSize-height={shadowMapSize}
        shadow-camera-near={0.5}
        shadow-camera-far={20}
        shadow-camera-left={-3.8}
        shadow-camera-right={3.8}
        shadow-camera-top={3.8}
        shadow-camera-bottom={-3.8}
        shadow-bias={-0.00025}
      />

      {/* Cool Lateral Fill Light */}
      <directionalLight
        position={[-4.2, 2.8, 2.4]}
        intensity={cfg.fillIntensity}
        color={preset === 'warehouse' ? '#FFE4C4' : '#C4DCF8'}
      />

      {/* Aerospace Silhouette Rim Lights */}
      <directionalLight position={[-1.8, 3.8, -3.5]} intensity={cfg.rimIntensity} color="#DCEBFF" />
      <directionalLight position={[2.2, 3.1, -3.2]} intensity={cfg.rimIntensity * 0.72} color="#E9F5E3" />

      {/* Studio HDRI Reflections */}
      <Environment
        resolution={quality === 'ultra' ? 512 : quality === 'high' ? 256 : quality === 'medium' ? 128 : 64}
        frames={1}
      >
        <Lightformer
          form="rect"
          intensity={preset === 'white_lab' ? 2.8 : 2.3}
          color="#FFFFFF"
          scale={[8, 2.8, 1]}
          position={[0, 5.6, 1.4]}
          rotation={[Math.PI / 2, 0, 0]}
        />
        <Lightformer
          form="rect"
          intensity={1.9}
          color={preset === 'warehouse' ? '#FFD7A3' : '#D4E6FC'}
          scale={[2.6, 5.2, 1]}
          position={[-4.6, 2.6, 2.0]}
          rotation={[0, Math.PI / 2.6, 0]}
        />
        <Lightformer
          form="rect"
          intensity={1.6}
          color="#EDF2F7"
          scale={[2.6, 5.2, 1]}
          position={[4.6, 2.5, 1.5]}
          rotation={[0, -Math.PI / 2.6, 0]}
        />
        <Lightformer
          form="rect"
          intensity={2.4}
          color="#E2F0FF"
          scale={[6.5, 2.5, 1]}
          position={[0, 3.5, -4.5]}
          rotation={[0.45, 0, 0]}
        />
        <Lightformer
          form="ring"
          intensity={0.75}
          color="#8BA0B8"
          scale={[5.5, 5.5, 1]}
          position={[0, -1.5, 0]}
          rotation={[-Math.PI / 2, 0, 0]}
        />
      </Environment>

      {/* Industrial Laboratory Floor & Calibration Plinth */}
      {showGround && (
        <group>
          <mesh rotation={[-Math.PI / 2, 0, 0]} position={[0, -0.001, 0]} receiveShadow>
            <circleGeometry args={[18, 64]} />
            <meshStandardMaterial
              color={cfg.floor}
              roughness={preset === 'white_lab' ? 0.42 : 0.62}
              roughnessMap={pbrMaps?.labFloorRoughness ?? null}
              metalness={preset === 'white_lab' ? 0.08 : 0.16}
              envMapIntensity={quality === 'ultra' ? 1.15 : 0.85}
            />
          </mesh>
          <mesh rotation={[-Math.PI / 2, 0, 0]} position={[0, 0.0015, 0]}>
            <ringGeometry args={[0.68, 0.71, 64]} />
            <meshBasicMaterial color={preset === 'white_lab' ? '#64748B' : '#2D3744'} />
          </mesh>
          <mesh rotation={[-Math.PI / 2, 0, 0]} position={[0, 0.0018, 0]}>
            <ringGeometry args={[0.74, 0.749, 64]} />
            <meshBasicMaterial color="#76E34D" transparent opacity={0.44} />
          </mesh>
          {/* Safety perimeter strips */}
          {preset !== 'dark_studio' && (
            <group position={[0, 0.0022, 0]}>
              {[
                [0, 1.48, 2.96, 0.04],
                [0, -1.48, 2.96, 0.04],
                [-1.48, 0, 0.04, 2.96],
                [1.48, 0, 0.04, 2.96],
              ].map(([x, z, w, d], i) => (
                <mesh key={i} rotation={[-Math.PI / 2, 0, 0]} position={[x!, 0, z!]}>
                  <planeGeometry args={[w!, d!]} />
                  <meshBasicMaterial color="#F5B942" transparent opacity={0.55} />
                </mesh>
              ))}
            </group>
          )}
        </group>
      )}

      {showGround && quality !== 'low' && (
        <ContactShadows
          position={[0, 0.002, 0]}
          frames={quality === 'ultra' ? 2 : 1}
          opacity={preset === 'white_lab' ? 0.42 : 0.62}
          scale={7.5}
          blur={1.8}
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

      {/* Environment 1: Engineering Studio */}
      {preset === 'dark_studio' && (
        <group name="engineering_studio_facility">
          {/* Overhead rectangular light rig */}
          {[-2.4, 2.4].map((x) => (
            <mesh key={`st_post_${x}`} position={[x, 1.75, -2.2]} castShadow receiveShadow>
              <boxGeometry args={[0.09, 3.5, 0.09]} />
              <meshStandardMaterial color="#1D2228" roughness={0.45} metalness={0.8} />
            </mesh>
          ))}
          <mesh position={[0, 3.45, -2.2]} receiveShadow>
            <boxGeometry args={[5.0, 0.1, 0.1]} />
            <meshStandardMaterial color="#272D36" roughness={0.45} metalness={0.82} />
          </mesh>
          {/* Softbox inspection bar */}
          <mesh position={[0, 3.36, -0.2]} receiveShadow>
            <boxGeometry args={[2.2, 0.06, 0.42]} />
            <meshStandardMaterial color="#181C21" roughness={0.4} metalness={0.75} />
          </mesh>
          <mesh position={[0, 3.325, -0.2]}>
            <boxGeometry args={[2.0, 0.01, 0.32]} />
            <meshBasicMaterial color="#E6F1FF" />
          </mesh>
          <CalibrationMarkerStand position={[1.18, 0, 0.92]} />
        </group>
      )}

      {/* Environment 2: Robotics Research Lab */}
      {preset === 'white_lab' && (
        <group name="robotics_research_lab_facility">
          <ChargingStationDock position={[1.38, 0, -0.98]} />
          <StorageRackUnit position={[-1.78, 0, -0.15]} rotationY={Math.PI * 0.35} />
          <CalibrationMarkerStand position={[1.18, 0, 0.92]} />
          {/* Rear cleanroom optical calibration partition */}
          <group position={[0, 1.35, -2.75]}>
            <mesh receiveShadow castShadow>
              <boxGeometry args={[3.6, 2.5, 0.08]} />
              <meshStandardMaterial color="#CBD4DF" roughness={0.55} metalness={0.18} />
            </mesh>
            <mesh position={[0, 0.95, 0.045]}>
              <boxGeometry args={[2.4, 0.04, 0.01]} />
              <meshBasicMaterial color="#76E34D" />
            </mesh>
          </group>
        </group>
      )}

      {/* Environment 3: Industrial Warehouse */}
      {preset === 'warehouse' && (
        <group name="warehouse_facility">
          {[-2.8, 2.8].map((x) =>
            [-2.5, 2.5].map((z) => (
              <mesh key={`${x}_${z}`} position={[x, 1.8, z]} castShadow receiveShadow>
                <boxGeometry args={[0.14, 3.6, 0.14]} />
                <meshStandardMaterial color="#272D35" roughness={0.6} metalness={0.72} />
              </mesh>
            )),
          )}
          {[-2.5, 2.5].map((z) => (
            <mesh key={`beam_${z}`} position={[0, 3.55, z]} receiveShadow>
              <boxGeometry args={[5.8, 0.14, 0.14]} />
              <meshStandardMaterial color="#353D47" roughness={0.55} metalness={0.78} />
            </mesh>
          ))}
          {[-2.75, 2.75].map((x) => (
            <mesh key={`rail_${x}`} position={[x, 3.55, 0]} receiveShadow>
              <boxGeometry args={[0.12, 0.12, 5.1]} />
              <meshStandardMaterial color="#353D47" roughness={0.55} metalness={0.78} />
            </mesh>
          ))}
          <ChargingStationDock position={[1.45, 0, -1.15]} />
          <StorageRackUnit position={[-1.95, 0, -0.55]} rotationY={Math.PI * 0.42} />
          <StorageRackUnit position={[-1.95, 0, 1.05]} rotationY={Math.PI * 0.42} />
          {/* Safety bollards */}
          {[
            [1.65, 1.55],
            [-1.55, 1.65],
          ].map(([bx, bz], i) => (
            <mesh key={`bollard_${i}`} position={[bx!, 0.38, bz!]} castShadow receiveShadow>
              <cylinderGeometry args={[0.055, 0.055, 0.76, 16]} />
              <meshStandardMaterial color="#F5B942" roughness={0.42} metalness={0.35} />
            </mesh>
          ))}
        </group>
      )}

      {showAxes && <axesHelper args={[0.85]} />}
    </>
  );
}
