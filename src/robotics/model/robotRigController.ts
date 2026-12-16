import * as THREE from 'three';
import { JOINT_DEFINITIONS, clampJointAngle } from '@/robotics/joints/jointConfig';
import { COMPONENT_MAP, COMPONENT_SPECS } from '@/robotics/model/robotSpec';
import { computeForwardKinematics, computeStabilityState } from '@/robotics/kinematics/kinematics';
import { evaluateMotionClip } from '@/robotics/motion/motionPresets';
import { computeSimulatedGroundTruthDetections } from '@/robotics/sensors/visionPerception';
import {
  dynamicLinkMatrices,
  emitVisionFrame,
  getLivePlaygroundObjects,
  liveFrameState,
} from '@/robotics/model/liveFrameState';
import type { PlaygroundObject, PoseMap, QualityPreset, RenderMode, SimulationMode } from '@/types/robotics';

export class RobotRigController {
  readonly rootGroup: THREE.Group;
  readonly explosionLines: THREE.LineSegments;
  readonly labelAnchor: THREE.Object3D;

  private readonly jointNodes: Record<string, THREE.Object3D> = {};
  private readonly linkNodes: Record<string, THREE.Object3D> = {};
  private readonly partNodes: Record<string, THREE.Object3D> = {};
  private readonly partChildMeshes: Record<string, THREE.Mesh[]> = {};
  private readonly originalPartPos: Record<string, THREE.Vector3> = {};
  private readonly originalLinkTrans: Record<
    string,
    { pos: THREE.Vector3; quat: THREE.Quaternion; scale: THREE.Vector3 }
  > = {};
  private readonly clonedMaterials: {
    partName: string;
    mat: THREE.MeshStandardMaterial;
    isStatusLed: boolean;
  }[] = [];
  private readonly skeletonDots: THREE.Mesh[] = [];
  private readonly skeletonGeo: THREE.SphereGeometry;
  private readonly skeletonMat: THREE.MeshBasicMaterial;
  private headCamera: THREE.PerspectiveCamera | null = null;

  private visionTarget: THREE.WebGLRenderTarget | null = null;
  private visionCanvas: HTMLCanvasElement | null = null;
  private depthMat: THREE.MeshDepthMaterial | null = null;

  constructor(sourceScene: THREE.Group) {
    this.rootGroup = sourceScene.clone(true);
    this.skeletonGeo = new THREE.SphereGeometry(0.016, 10, 10);
    this.skeletonMat = new THREE.MeshBasicMaterial({ color: '#76E34D' });
    this.labelAnchor = new THREE.Object3D();
    this.labelAnchor.name = 'selected_part_label_anchor';

    const lineGeo = new THREE.BufferGeometry();
    const lineMat = new THREE.LineBasicMaterial({ color: '#475569', transparent: true, opacity: 0.72 });
    this.explosionLines = new THREE.LineSegments(lineGeo, lineMat);
    this.explosionLines.visible = false;
    this.explosionLines.frustumCulled = false;

    this.indexScene();
  }

  private findOwningPartName(obj: THREE.Object3D): string | null {
    let cur: THREE.Object3D | null = obj;
    while (cur) {
      if (cur.name.startsWith('part_') && COMPONENT_MAP[cur.name]) {
        return cur.name;
      }
      cur = cur.parent;
    }
    return null;
  }

  private indexScene(): void {
    this.rootGroup.traverse((obj) => {
      if (obj.name.startsWith('j_')) {
        this.jointNodes[obj.name] = obj;
        const dot = new THREE.Mesh(this.skeletonGeo, this.skeletonMat);
        dot.visible = false;
        dot.name = `skel_dot_${obj.name}`;
        obj.add(dot);
        this.skeletonDots.push(dot);
      } else if (obj.name.startsWith('link_')) {
        this.linkNodes[obj.name] = obj;
        this.originalLinkTrans[obj.name] = {
          pos: obj.position.clone(),
          quat: obj.quaternion.clone(),
          scale: obj.scale.clone(),
        };
      } else if (obj.name.startsWith('part_') && COMPONENT_MAP[obj.name]) {
        this.partNodes[obj.name] = obj;
        this.originalPartPos[obj.name] = obj.position.clone();
        if (!this.partChildMeshes[obj.name]) {
          this.partChildMeshes[obj.name] = [];
        }
      }

      if ((obj as THREE.Mesh).isMesh && !obj.name.startsWith('skel_dot_')) {
        const mesh = obj as THREE.Mesh;
        const ownerName = this.findOwningPartName(mesh);
        if (ownerName) {
          if (!this.partChildMeshes[ownerName]) {
            this.partChildMeshes[ownerName] = [];
          }
          this.partChildMeshes[ownerName]!.push(mesh);

          const rawMat = mesh.material;
          if (Array.isArray(rawMat)) {
            mesh.material = rawMat.map((m) => {
              const cm = (m as THREE.MeshStandardMaterial).clone();
              this.clonedMaterials.push({
                partName: ownerName,
                mat: cm,
                isStatusLed: cm.name.includes('StatusLED'),
              });
              return cm;
            });
          } else if (rawMat) {
            const cm = (rawMat as THREE.MeshStandardMaterial).clone();
            mesh.material = cm;
            this.clonedMaterials.push({
              partName: ownerName,
              mat: cm,
              isStatusLed: cm.name.includes('StatusLED'),
            });
          }
        }
        mesh.castShadow = true;
        mesh.receiveShadow = true;
      }
    });

    const headLink = this.linkNodes['link_head'];
    if (headLink) {
      // Wide-angle stereo optics tilted downward (-39 deg) so workbench objects sit directly inside initial FOV
      const cam = new THREE.PerspectiveCamera(72, 480 / 300, 0.16, 6.5);
      cam.position.set(0, 0.165, 0.105);
      cam.up.set(0, 1, 0);
      cam.lookAt(0, -0.52, 0.8);
      headLink.add(cam);
      this.headCamera = cam;
    }
  }

  applyQuality(quality: QualityPreset): void {
    const cast = quality !== 'low';
    for (const meshes of Object.values(this.partChildMeshes)) {
      for (const mesh of meshes) {
        mesh.castShadow = cast;
      }
    }
  }

  restoreKinematicLinkTransforms(): void {
    for (const [linkId, linkObj] of Object.entries(this.linkNodes)) {
      const orig = this.originalLinkTrans[linkId];
      if (!orig) continue;
      linkObj.position.copy(orig.pos);
      linkObj.quaternion.copy(orig.quat);
      linkObj.scale.copy(orig.scale);
      linkObj.updateMatrixWorld(true);
    }
  }

  snapKinematicPose(pose: PoseMap): void {
    for (const jDef of JOINT_DEFINITIONS) {
      const val = clampJointAngle(jDef.id, pose[jDef.id] ?? jDef.defaultAngle);
      liveFrameState.measuredAngles[jDef.id] = val;
      liveFrameState.jointVelocities[jDef.id] = 0;
      const node = this.jointNodes[jDef.id];
      if (node) {
        node.rotation[jDef.axis] = val;
      }
    }
    this.rootGroup.updateMatrixWorld(true);
    const fk = computeForwardKinematics(liveFrameState.measuredAngles);
    liveFrameState.endEffectors = fk.endEffectors;
    liveFrameState.stability = computeStabilityState(liveFrameState.measuredAngles);
  }

  applyRenderMode(renderMode: RenderMode, selectedComponentId: string | null): void {
    for (const dot of this.skeletonDots) {
      dot.visible = renderMode === 'skeleton';
    }

    for (const [partName, meshes] of Object.entries(this.partChildMeshes)) {
      const spec = COMPONENT_MAP[partName];
      const isArmorPanel = spec?.category === 'Body Panels';
      for (const mesh of meshes) {
        mesh.visible = renderMode === 'skeleton' ? !isArmorPanel : true;
      }
    }

    for (const entry of this.clonedMaterials) {
      const { partName, mat, isStatusLed } = entry;
      const spec = COMPONENT_MAP[partName];
      const isSelected = selectedComponentId === partName;
      const isArmorPanel = spec?.category === 'Body Panels';

      mat.wireframe = renderMode === 'wireframe';

      if (renderMode === 'xray' && isArmorPanel) {
        mat.transparent = true;
        mat.opacity = 0.2;
        mat.depthWrite = false;
      } else {
        mat.transparent = false;
        mat.opacity = 1.0;
        mat.depthWrite = true;
      }

      if (isStatusLed) {
        mat.emissive.set('#76E34D');
        mat.emissiveIntensity = 2.2;
      } else if (isSelected) {
        mat.emissive.set('#76E34D');
        mat.emissiveIntensity = 0.16;
      } else {
        mat.emissive.set('#000000');
        mat.emissiveIntensity = 0.0;
      }
      mat.needsUpdate = true;
    }
  }

  applyExplodedView(explodedFactor: number, selectedComponentId: string | null): void {
    for (const [partName, node] of Object.entries(this.partNodes)) {
      const orig = this.originalPartPos[partName];
      const spec = COMPONENT_MAP[partName];
      if (!orig) continue;
      if (explodedFactor === 0 || !spec) {
        node.position.copy(orig);
      } else {
        node.position.set(
          orig.x + spec.explodeVector[0] * explodedFactor,
          orig.y + spec.explodeVector[1] * explodedFactor,
          orig.z + spec.explodeVector[2] * explodedFactor,
        );
      }
    }

    this.rootGroup.updateMatrixWorld(true);

    if (explodedFactor > 0.02) {
      const positions: number[] = [];
      const a = new THREE.Vector3();
      const b = new THREE.Vector3();
      for (const spec of COMPONENT_SPECS) {
        const linkObj = this.linkNodes[spec.linkId];
        const partObj = this.partNodes[spec.id];
        if (!linkObj || !partObj) continue;
        linkObj.getWorldPosition(a);
        partObj.getWorldPosition(b);
        positions.push(a.x, a.y, a.z, b.x, b.y, b.z);
      }
      this.explosionLines.geometry.setAttribute(
        'position',
        new THREE.Float32BufferAttribute(positions, 3),
      );
      this.explosionLines.geometry.computeBoundingSphere();
      this.explosionLines.visible = true;
    } else {
      this.explosionLines.visible = false;
    }

    this.updateLabelAnchor(selectedComponentId);
  }

  updateLabelAnchor(selectedComponentId: string | null): void {
    if (selectedComponentId && this.partNodes[selectedComponentId]) {
      const v = new THREE.Vector3();
      this.partNodes[selectedComponentId]!.getWorldPosition(v);
      this.labelAnchor.position.set(v.x, v.y + 0.08, v.z);
    }
  }

  stepJoints(
    dt: number,
    simulationMode: SimulationMode,
    targetAngles: PoseMap,
    selectedComponentId: string | null,
    options?: {
      emergencyStopped?: boolean;
      motorStrengths?: Record<string, number>;
      jointDampings?: Record<string, number>;
    },
  ): void {
    const emergencyStopped = options?.emergencyStopped ?? false;
    const motorStrengths = options?.motorStrengths;
    const jointDampings = options?.jointDampings;

    if (simulationMode === 'kinematic') {
      if (emergencyStopped) {
        for (const jDef of JOINT_DEFINITIONS) {
          liveFrameState.jointVelocities[jDef.id] = 0;
          const node = this.jointNodes[jDef.id];
          if (node) {
            node.rotation[jDef.axis] = liveFrameState.measuredAngles[jDef.id] ?? jDef.defaultAngle;
          }
        }
      } else {
        const safeDt = Math.max(dt, 1 / 120);
        for (const jDef of JOINT_DEFINITIONS) {
          const target = clampJointAngle(
            jDef.id,
            targetAngles[jDef.id] ?? jDef.defaultAngle,
          );
          const kp = motorStrengths?.[jDef.id] ?? jDef.defaultMotorStrength;
          const kd = Math.max(0.2, jointDampings?.[jDef.id] ?? jDef.defaultDamping);
          const omega = Math.min(
            24,
            Math.max(
              4,
              14 *
                Math.sqrt(kp / Math.max(1, jDef.defaultMotorStrength)) *
                Math.pow(jDef.defaultDamping / kd, 0.35),
            ),
          );
          const smoothRate = 1 - Math.exp(-omega * safeDt);
          const prev = liveFrameState.measuredAngles[jDef.id] ?? jDef.defaultAngle;
          const maxDelta = jDef.maxVelocity * safeDt;
          const desiredDelta = (target - prev) * smoothRate;
          const clampedDelta = Math.max(-maxDelta, Math.min(maxDelta, desiredDelta));
          const nextVal = clampJointAngle(jDef.id, prev + clampedDelta);

          liveFrameState.measuredAngles[jDef.id] = nextVal;
          liveFrameState.jointVelocities[jDef.id] = dt > 0 ? (nextVal - prev) / dt : 0;

          const node = this.jointNodes[jDef.id];
          if (node) {
            node.rotation[jDef.axis] = nextVal;
          }
        }
      }

      const fk = computeForwardKinematics(liveFrameState.measuredAngles);
      liveFrameState.endEffectors = fk.endEffectors;
      liveFrameState.stability = computeStabilityState(liveFrameState.measuredAngles);
    } else {
      // Clear residual kinematic joint pivot rotations so dynamic link matrices apply cleanly in world space
      for (const jDef of JOINT_DEFINITIONS) {
        const jNode = this.jointNodes[jDef.id];
        if (jNode) jNode.rotation[jDef.axis] = 0;
      }
      this.rootGroup.updateMatrixWorld(true);

      // Update rigid links strictly top-down so child parent.matrixWorld is exact
      const linkOrder = [
        'link_pelvis',
        'link_torso',
        'link_head',
        'link_l_upper_arm',
        'link_l_forearm',
        'link_l_hand',
        'link_r_upper_arm',
        'link_r_forearm',
        'link_r_hand',
        'link_l_thigh',
        'link_l_shin',
        'link_l_foot',
        'link_r_thigh',
        'link_r_shin',
        'link_r_foot',
      ];
      for (const linkId of linkOrder) {
        const linkObj = this.linkNodes[linkId];
        const dynMat = dynamicLinkMatrices[linkId];
        if (!linkObj || !dynMat || !linkObj.parent) continue;
        linkObj.parent.updateMatrixWorld();
        const invParent = linkObj.parent.matrixWorld.clone().invert();
        const localMat = invParent.multiply(dynMat);
        localMat.decompose(linkObj.position, linkObj.quaternion, linkObj.scale);
        linkObj.updateMatrixWorld(true);
      }

      // Extract real relative hinge/joint angles & velocities from dynamic Rapier rigid bodies
      const extractRelEuler = (
        parentId: string,
        childId: string,
        order: THREE.EulerOrder,
      ): THREE.Euler | null => {
        const pMat = dynamicLinkMatrices[parentId];
        const cMat = dynamicLinkMatrices[childId];
        if (!pMat || !cMat) return null;
        const pQ = new THREE.Quaternion().setFromRotationMatrix(pMat);
        const cQ = new THREE.Quaternion().setFromRotationMatrix(cMat);
        const relQ = pQ.invert().multiply(cQ);
        return new THREE.Euler().setFromQuaternion(relQ, order);
      };

      const dynamicExtracted: Record<string, number> = {};
      const waistE = extractRelEuler('link_pelvis', 'link_torso', 'YXZ');
      if (waistE) {
        dynamicExtracted['j_waist_yaw'] = waistE.y;
        dynamicExtracted['j_waist_pitch'] = waistE.x;
        dynamicExtracted['j_waist_roll'] = waistE.z;
      }
      const neckE = extractRelEuler('link_torso', 'link_head', 'YXZ');
      if (neckE) {
        dynamicExtracted['j_neck_yaw'] = neckE.y;
        dynamicExtracted['j_neck_pitch'] = neckE.x;
      }
      for (const side of ['l', 'r'] as const) {
        const sh = extractRelEuler('link_torso', `link_${side}_upper_arm`, 'XZY');
        if (sh) {
          dynamicExtracted[`j_${side}_shoulder_pitch`] = sh.x;
          dynamicExtracted[`j_${side}_shoulder_roll`] = sh.z;
          dynamicExtracted[`j_${side}_shoulder_yaw`] = sh.y;
        }
        const el = extractRelEuler(`link_${side}_upper_arm`, `link_${side}_forearm`, 'XYZ');
        if (el) {
          dynamicExtracted[`j_${side}_elbow_pitch`] = el.x;
          dynamicExtracted[`j_${side}_forearm_roll`] = el.y;
        }
        const wr = extractRelEuler(`link_${side}_forearm`, `link_${side}_hand`, 'XZY');
        if (wr) {
          dynamicExtracted[`j_${side}_wrist_pitch`] = wr.x;
          dynamicExtracted[`j_${side}_wrist_roll`] = wr.z;
        }
        const hp = extractRelEuler('link_pelvis', `link_${side}_thigh`, 'YZX');
        if (hp) {
          dynamicExtracted[`j_${side}_hip_yaw`] = hp.y;
          dynamicExtracted[`j_${side}_hip_roll`] = hp.z;
          dynamicExtracted[`j_${side}_hip_pitch`] = hp.x;
        }
        const kn = extractRelEuler(`link_${side}_thigh`, `link_${side}_shin`, 'XYZ');
        if (kn) {
          dynamicExtracted[`j_${side}_knee_pitch`] = kn.x;
        }
        const an = extractRelEuler(`link_${side}_shin`, `link_${side}_foot`, 'XZY');
        if (an) {
          dynamicExtracted[`j_${side}_ankle_pitch`] = an.x;
          dynamicExtracted[`j_${side}_ankle_roll`] = an.z;
        }
      }

      for (const jDef of JOINT_DEFINITIONS) {
        const prev = liveFrameState.measuredAngles[jDef.id] ?? jDef.defaultAngle;
        if (jDef.id in dynamicExtracted) {
          const nextVal = clampJointAngle(jDef.id, dynamicExtracted[jDef.id]!);
          liveFrameState.measuredAngles[jDef.id] = nextVal;
          liveFrameState.jointVelocities[jDef.id] = dt > 0 ? (nextVal - prev) / dt : 0;
        } else {
          liveFrameState.jointVelocities[jDef.id] = 0;
        }
      }

      const headMat = dynamicLinkMatrices['link_head'];
      if (headMat) {
        const camPos = new THREE.Vector3(0, 0.165, 0.095).applyMatrix4(headMat);
        const fwd = new THREE.Vector3(0, 0, 1)
          .applyMatrix4(new THREE.Matrix4().extractRotation(headMat))
          .normalize();
        liveFrameState.endEffectors.headCamera = [camPos.x, camPos.y, camPos.z];
        liveFrameState.endEffectors.headForward = [fwd.x, fwd.y, fwd.z];
      }
      const lFootMat = dynamicLinkMatrices['link_l_foot'];
      if (lFootMat) {
        const lf = new THREE.Vector3(0, -0.075, 0.03).applyMatrix4(lFootMat);
        liveFrameState.endEffectors.leftFoot = [lf.x, lf.y, lf.z];
      }
      const rFootMat = dynamicLinkMatrices['link_r_foot'];
      if (rFootMat) {
        const rf = new THREE.Vector3(0, -0.075, 0.03).applyMatrix4(rFootMat);
        liveFrameState.endEffectors.rightFoot = [rf.x, rf.y, rf.z];
      }
    }

    this.updateLabelAnchor(selectedComponentId);
  }

  sampleClipAt(
    clip: Parameters<typeof evaluateMotionClip>[0],
    timeSec: number,
  ): PoseMap {
    return evaluateMotionClip(clip, timeSec);
  }

  renderHeadCamera(
    gl: THREE.WebGLRenderer,
    rootScene: THREE.Scene,
    width: number,
    height: number,
    fov: number,
    mode: 'rgb' | 'depth',
    playgroundObjects: PlaygroundObject[],
  ): string | null {
    const headCam = this.headCamera;
    if (!headCam) return null;

    headCam.fov = fov;
    headCam.aspect = width / height;
    headCam.updateProjectionMatrix();
    headCam.updateMatrixWorld();

    if (
      !this.visionTarget ||
      this.visionTarget.width !== width ||
      this.visionTarget.height !== height
    ) {
      this.visionTarget?.dispose();
      this.visionTarget = new THREE.WebGLRenderTarget(width, height, {
        minFilter: THREE.LinearFilter,
        magFilter: THREE.LinearFilter,
        format: THREE.RGBAFormat,
      });
    }

    if (!this.visionCanvas) {
      this.visionCanvas = document.createElement('canvas');
    }
    const outCanvas = this.visionCanvas;
    if (outCanvas.width !== width || outCanvas.height !== height) {
      outCanvas.width = width;
      outCanvas.height = height;
    }

    const prevTarget = gl.getRenderTarget();
    const prevOverride = rootScene.overrideMaterial;

    const visorObj = this.partNodes['part_head_visor'];
    const shellObj = this.partNodes['part_head_shell_upper'];
    const prevVisorVis = visorObj?.visible ?? true;
    const prevShellVis = shellObj?.visible ?? true;
    if (visorObj) visorObj.visible = false;
    if (shellObj) shellObj.visible = false;

    if (mode === 'depth') {
      if (!this.depthMat) {
        this.depthMat = new THREE.MeshDepthMaterial();
      }
      rootScene.overrideMaterial = this.depthMat;
    }

    gl.setRenderTarget(this.visionTarget);
    gl.render(rootScene, headCam);
    gl.setRenderTarget(prevTarget);
    rootScene.overrideMaterial = prevOverride;

    if (visorObj) visorObj.visible = prevVisorVis;
    if (shellObj) shellObj.visible = prevShellVis;

    const pixels = new Uint8Array(width * height * 4);
    gl.readRenderTargetPixels(this.visionTarget, 0, 0, width, height, pixels);

    const ctx = outCanvas.getContext('2d');
    if (ctx) {
      const img = ctx.createImageData(width, height);
      for (let row = 0; row < height; row++) {
        const srcOff = (height - 1 - row) * width * 4;
        const dstOff = row * width * 4;
        img.data.set(pixels.subarray(srcOff, srcOff + width * 4), dstOff);
      }
      ctx.putImageData(img, 0, 0);
      emitVisionFrame(outCanvas);
    }

    liveFrameState.headDetections = computeSimulatedGroundTruthDetections(
      headCam,
      getLivePlaygroundObjects(playgroundObjects),
    );

    return outCanvas.toDataURL('image/png');
  }

  dispose(): void {
    this.skeletonGeo.dispose();
    this.skeletonMat.dispose();
    for (const entry of this.clonedMaterials) {
      entry.mat.dispose();
    }
    this.explosionLines.geometry.dispose();
    (this.explosionLines.material as THREE.Material).dispose();
    this.visionTarget?.dispose();
    this.depthMat?.dispose();
  }
}
