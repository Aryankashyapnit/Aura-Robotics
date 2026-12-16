import * as THREE from 'three';
import type { DetectedSceneObject, PlaygroundObject } from '@/types/robotics';

/**
 * Computes projected 2D bounding boxes in normalized image space [0..1]
 * from exact 3D scene object metadata and the active head camera view/projection matrices.
 * Explicitly labeled as simulated ground-truth perception (not ML visual inference).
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
    const half = new THREE.Vector3(obj.scale[0] * 0.5, obj.scale[1] * 0.5, obj.scale[2] * 0.5);
    const box = new THREE.Box3(center.clone().sub(half), center.clone().add(half));

    if (!frustum.intersectsBox(box)) continue;

    // Project 8 AABB corners into NDC [-1, 1]
    const corners = [
      new THREE.Vector3(box.min.x, box.min.y, box.min.z),
      new THREE.Vector3(box.min.x, box.min.y, box.max.z),
      new THREE.Vector3(box.min.x, box.max.y, box.min.z),
      new THREE.Vector3(box.min.x, box.max.y, box.max.z),
      new THREE.Vector3(box.max.x, box.min.y, box.min.z),
      new THREE.Vector3(box.max.x, box.min.y, box.max.z),
      new THREE.Vector3(box.max.x, box.max.y, box.min.z),
      new THREE.Vector3(box.max.x, box.max.y, box.max.z),
    ];

    let minX = Infinity;
    let maxX = -Infinity;
    let minY = Infinity;
    let maxY = -Infinity;
    let anyInFront = false;

    for (const c of corners) {
      const p = c.clone().project(camera);
      if (p.z <= 1.0) anyInFront = true;
      const nx = (p.x + 1) * 0.5;
      const ny = (1 - p.y) * 0.5; // Top-left origin for 2D overlay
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
