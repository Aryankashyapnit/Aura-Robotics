import { useEffect, useRef, type ComponentRef } from 'react';
import { useFrame, useThree } from '@react-three/fiber';
import { OrbitControls, OrthographicCamera, PerspectiveCamera } from '@react-three/drei';
import * as THREE from 'three';
import type { CameraPreset } from '@/types/robotics';
import { showcaseCameraOverride } from '@/robotics/model/liveFrameState';
import { useUiStore } from '@/stores/useUiStore';
import { useTelemetryStore } from '@/stores/useTelemetryStore';

const PRESET_VIEWS: Record<
  CameraPreset,
  { pos: [number, number, number]; target: [number, number, number] }
> = {
  isometric: { pos: [1.74, 1.44, 2.38], target: [0, 0.96, 0.04] },
  front: { pos: [0, 0.98, 2.55], target: [0, 0.92, 0] },
  back: { pos: [0, 0.98, -2.55], target: [0, 0.92, 0] },
  left: { pos: [2.55, 0.98, 0], target: [0, 0.92, 0] },
  right: { pos: [-2.55, 0.98, 0], target: [0, 0.92, 0] },
  top: { pos: [0, 3.4, 0.01], target: [0, 0.9, 0] },
};

export function CameraRig() {
  const cameraPreset = useUiStore((s) => s.cameraPreset);
  const cameraResetNonce = useUiStore((s) => s.cameraResetNonce);
  const orthographic = useUiStore((s) => s.orthographic);
  const reducedMotion = useUiStore((s) => s.reducedMotion);
  const screenshotTrigger = useUiStore((s) => s.screenshotTrigger);

  const controlsRef = useRef<ComponentRef<typeof OrbitControls> | null>(null);
  const perspRef = useRef<THREE.PerspectiveCamera | null>(null);
  const orthoRef = useRef<THREE.OrthographicCamera | null>(null);
  const transitionGoalRef = useRef<{
    pos: THREE.Vector3;
    target: THREE.Vector3;
  } | null>(null);
  const { gl, scene, camera } = useThree();

  // Apply smooth or instant camera preset transition
  useEffect(() => {
    const view = PRESET_VIEWS[cameraPreset];
    if (reducedMotion || orthographic) {
      transitionGoalRef.current = null;
      const activeCam = orthographic ? orthoRef.current : perspRef.current;
      if (activeCam) {
        activeCam.position.set(...view.pos);
        activeCam.lookAt(...view.target);
        activeCam.updateProjectionMatrix();
      }
      if (controlsRef.current) {
        controlsRef.current.target.set(...view.target);
        controlsRef.current.update();
      }
    } else {
      transitionGoalRef.current = {
        pos: new THREE.Vector3(...view.pos),
        target: new THREE.Vector3(...view.target),
      };
    }
  }, [cameraPreset, cameraResetNonce, orthographic, reducedMotion]);

  // Smooth preset ease & Showcase cinematic camera trajectory
  useFrame((_, rawDelta) => {
    const dt = Math.min(rawDelta, 0.05);
    const activeCam = orthographic ? orthoRef.current : perspRef.current;
    const ctrl = controlsRef.current;
    if (!activeCam || !ctrl) return;

    if (showcaseCameraOverride.active) {
      const alpha = 1 - Math.exp(-3.2 * dt);
      activeCam.position.lerp(new THREE.Vector3(...showcaseCameraOverride.active.position), alpha);
      ctrl.target.lerp(new THREE.Vector3(...showcaseCameraOverride.active.target), alpha);
      ctrl.update();
      return;
    }

    const goal = transitionGoalRef.current;
    if (goal) {
      const alpha = 1 - Math.exp(-9.5 * dt);
      activeCam.position.lerp(goal.pos, alpha);
      ctrl.target.lerp(goal.target, alpha);
      ctrl.update();
      if (
        activeCam.position.distanceTo(goal.pos) < 0.015 &&
        ctrl.target.distanceTo(goal.target) < 0.01
      ) {
        activeCam.position.copy(goal.pos);
        ctrl.target.copy(goal.target);
        ctrl.update();
        transitionGoalRef.current = null;
      }
    }
  });

  // Screenshot export handler
  const lastTriggerRef = useRef(screenshotTrigger);
  useEffect(() => {
    if (screenshotTrigger === lastTriggerRef.current) return;
    lastTriggerRef.current = screenshotTrigger;
    try {
      gl.render(scene, camera);
      const dataUrl = gl.domElement.toDataURL('image/png');
      const a = document.createElement('a');
      a.href = dataUrl;
      a.download = `aura-mk02-viewport-${Date.now()}.png`;
      document.body.appendChild(a);
      a.click();
      document.body.removeChild(a);
      useTelemetryStore.getState().logEvent('success', 'STUDIO', 'Exported viewport PNG screenshot.');
    } catch (err) {
      useTelemetryStore
        .getState()
        .logEvent('error', 'STUDIO', `Screenshot failed: ${err instanceof Error ? err.message : 'unknown error'}`);
    }
  }, [screenshotTrigger, gl, scene, camera]);

  return (
    <>
      <PerspectiveCamera
        ref={perspRef}
        makeDefault={!orthographic}
        fov={38}
        near={0.05}
        far={60}
        position={[1.74, 1.44, 2.38]}
      />
      <OrthographicCamera
        ref={orthoRef}
        makeDefault={orthographic}
        zoom={250}
        near={0.05}
        far={60}
        position={[1.74, 1.44, 2.38]}
      />
      <OrbitControls
        ref={controlsRef}
        makeDefault
        enableDamping
        dampingFactor={0.08}
        minDistance={0.45}
        maxDistance={12}
        maxPolarAngle={Math.PI * 0.495}
        target={[0, 0.96, 0.04]}
        onStart={() => {
          transitionGoalRef.current = null;
        }}
      />
    </>
  );
}
