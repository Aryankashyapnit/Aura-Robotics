import * as THREE from 'three';
import { liveObjectQuaternions } from '@/robotics/model/liveFrameState';
import type { DetectedSceneObject, PlaygroundObject } from '@/types/robotics';

/**
 * Computes projected 2D oriented bounding boxes in normalized image space [0..1]
 * from live 3D object transforms and active head camera view/projection matrices.
 * Explicitly labeled as simulated ground-truth perception (not neural CV inference).
 */
export function computeSimulatedGroundTruthDetections(
  camera: THREE.PerspectiveCamera,
  objects: PlaygroundObject[],
): DetectedSceneObject[] {
  camera.updateMatrixWorld();
  camera.updateProjectionMatrix();

  const frustum = new THREE.Frustum();
  const projScreenMatrix = new THREE.Matrix4().multiplyMatrices(
    camera.projectionMatrix,
    camera.matrixWorldInverse,
  );
  frustum.setFromProjectionMatrix(projScreenMatrix);

  const detections: DetectedSceneObject[] = [];
  const camWorldPos = new THREE.Vector3();
  camera.getWorldPosition(camWorldPos);

  for (const obj of objects) {
    const center = new THREE.Vector3(...obj.position);
    const liveQuat = liveObjectQuaternions[obj.id];
    const quat = liveQuat
      ? new THREE.Quaternion(...liveQuat)
      : new THREE.Quaternion().setFromEuler(new THREE.Euler(...obj.rotation));

    const hx = obj.scale[0] * 0.5;
    const hy = obj.scale[1] * 0.5;
    const hz = obj.scale[2] * 0.5;

    const corners: THREE.Vector3[] = [];
    for (const sx of [-1, 1]) {
      for (const sy of [-1, 1]) {
        for (const sz of [-1, 1]) {
          corners.push(
            new THREE.Vector3(sx * hx, sy * hy, sz * hz)
              .applyQuaternion(quat)
              .add(center),
          );
        }
      }
    }

    const box = new THREE.Box3().setFromPoints(corners);
    if (!frustum.intersectsBox(box)) continue;

    let minX = Infinity;
    let maxX = -Infinity;
    let minY = Infinity;
    let maxY = -Infinity;
    let anyInFront = false;

    for (const c of corners) {
      const p = c.clone().project(camera);
      if (p.z <= 1.0) anyInFront = true;
      const nx = (p.x + 1) * 0.5;
      const ny = (1 - p.y) * 0.5;
      minX = Math.min(minX, nx);
      maxX = Math.max(maxX, nx);
      minY = Math.min(minY, ny);
      maxY = Math.max(maxY, ny);
    }

    if (!anyInFront) continue;

    const clampedMinX = Math.max(0, Math.min(1, minX));
    const clampedMaxX = Math.max(0, Math.min(1, maxX));
    const clampedMinY = Math.max(0, Math.min(1, minY));
    const clampedMaxY = Math.max(0, Math.min(1, maxY));

    const w = clampedMaxX - clampedMinX;
    const h = clampedMaxY - clampedMinY;
    if (w < 0.015 || h < 0.015) continue;

    detections.push({
      id: obj.id,
      label: obj.name,
      category: obj.type,
      bbox2d: [clampedMinX, clampedMinY, w, h],
      distanceMeters: camWorldPos.distanceTo(center),
      worldPosition: obj.position,
      source: 'simulated_ground_truth',
    });
  }

  return detections.sort((a, b) => a.distanceMeters - b.distanceMeters);
}
