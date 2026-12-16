import { useEffect, useMemo, useRef } from 'react';
import { useFrame } from '@react-three/fiber';
import { Html, useGLTF } from '@react-three/drei';
import { JOINT_MAP, estimateJointPdTorqueNm } from '@/robotics/joints/jointConfig';
import { COMPONENT_MAP } from '@/robotics/model/robotSpec';
import { RobotRigController } from '@/robotics/model/robotRigController';
import { stepManipulationFrame } from '@/robotics/manipulation/manipulationController';
import {
  resetLocomotionToOrigin,
  stepLocomotionFrame,
} from '@/robotics/kinematics/steppingController';
import { stepMissionQueueFrame } from '@/robotics/mission/missionExecutor';
import { getLivePlaygroundObjects, liveFrameState } from '@/robotics/model/liveFrameState';
import { clampJointAngle } from '@/robotics/joints/jointConfig';
import { useRobotStore } from '@/stores/useRobotStore';
import { useSimulationStore } from '@/stores/useSimulationStore';
import { useUiStore } from '@/stores/useUiStore';
import { useTelemetryStore } from '@/stores/useTelemetryStore';

useGLTF.setDecoderPath('/draco/');

const LINK_TO_PRIMARY_JOINT: Record<string, string> = {
  link_head: 'j_neck_yaw',
  link_torso: 'j_waist_pitch',
  link_pelvis: 'j_waist_yaw',
  link_l_upper_arm: 'j_l_shoulder_pitch',
  link_l_forearm: 'j_l_elbow_pitch',
  link_l_hand: 'j_l_wrist_pitch',
  link_r_upper_arm: 'j_r_shoulder_pitch',
  link_r_forearm: 'j_r_elbow_pitch',
  link_r_hand: 'j_r_wrist_pitch',
  link_l_thigh: 'j_l_hip_pitch',
  link_l_shin: 'j_l_knee_pitch',
  link_l_foot: 'j_l_ankle_pitch',
  link_r_thigh: 'j_r_hip_pitch',
  link_r_shin: 'j_r_knee_pitch',
  link_r_foot: 'j_r_ankle_pitch',
};

export function AuraRobotModel() {
  const gltf = useGLTF('/models/aura-mk02.glb');
  const controller = useMemo(() => new RobotRigController(gltf.scene), [gltf.scene]);

  const renderMode = useUiStore((s) => s.renderMode);
  const showLabels = useUiStore((s) => s.showLabels);
  const showColliders = useUiStore((s) => s.showColliders);
  const quality = useUiStore((s) => s.qualityPreset);
  const activeModule = useUiStore((s) => s.activeModule);
  const showcaseActive = useUiStore((s) => s.showcaseActive);
  const visionCfg = useUiStore((s) => s.vision);
  const captureFrameTrigger = useUiStore((s) => s.captureFrameTrigger);

  const selectedComponentId = useRobotStore((s) => s.selectedComponentId);
  const explodedFactor = useRobotStore((s) => s.explodedFactor);
  const simulationMode = useSimulationStore((s) => s.simulationMode);
  const physicsResetNonce = useSimulationStore((s) => s.physicsResetNonce);

  const telemetryTimerRef = useRef(0);
  const simTimeAccRef = useRef(0);
  const visionTimerRef = useRef(0);
  const fpsSmoothRef = useRef<number | null>(null);
  const physicsWallClockRef = useRef(0);
  const lastRapierStepRef = useRef(liveFrameState.rapierStepCount);
  const clipPlaybackTimeRef = useRef(0);
  const wasClipPlayingRef = useRef(false);
  const lastStepNonceRef = useRef(useSimulationStore.getState().stepRequestCount);
  const lastCaptureNonceRef = useRef(captureFrameTrigger);
  const lastSimModeRef = useRef(simulationMode);
  const lastResetNonceRef = useRef(physicsResetNonce);

  useEffect(() => {
    return () => controller.dispose();
  }, [controller]);

  useEffect(() => {
    controller.applyQuality(quality);
  }, [controller, quality]);

  useEffect(() => {
    if (physicsResetNonce > 0) {
      resetLocomotionToOrigin();
    }
  }, [physicsResetNonce]);

  useEffect(() => {
    if (simulationMode === 'kinematic') {
      controller.restoreKinematicLinkTransforms();
      controller.snapKinematicPose(
        useRobotStore.getState().targetAngles,
        useSimulationStore.getState().playgroundObjects,
      );
    }
  }, [controller, simulationMode, physicsResetNonce]);

  useEffect(() => {
    controller.applyRenderMode(renderMode, selectedComponentId);
  }, [controller, renderMode, selectedComponentId]);

  useEffect(() => {
    controller.setShowColliders(showColliders);
  }, [controller, showColliders]);

  useEffect(() => {
    controller.applyExplodedView(explodedFactor, selectedComponentId);
  }, [controller, explodedFactor, selectedComponentId]);

  useFrame((state, rawDelta) => {
    const safeWallDt = Math.max(rawDelta, 1 / 240);
    const dt = Math.min(rawDelta, 0.25);
    const instFps = Math.min(240, 1 / safeWallDt);
    fpsSmoothRef.current =
      fpsSmoothRef.current === null ? instFps : fpsSmoothRef.current * 0.85 + instFps * 0.15;
    liveFrameState.fps = fpsSmoothRef.current;

    const simState = useSimulationStore.getState();
    const robotState = useRobotStore.getState();
    if (
      simState.simulationMode === 'kinematic' &&
      (lastSimModeRef.current !== simState.simulationMode ||
        lastResetNonceRef.current !== simState.physicsResetNonce)
    ) {
      controller.restoreKinematicLinkTransforms();
      controller.snapKinematicPose(robotState.targetAngles, simState.playgroundObjects);
    }
    lastSimModeRef.current = simState.simulationMode;
    lastResetNonceRef.current = simState.physicsResetNonce;

    const stepRequested = simState.stepRequestCount !== lastStepNonceRef.current;
    if (stepRequested) {
      lastStepNonceRef.current = simState.stepRequestCount;
    }

    const activeDt = simState.isPlaying
      ? dt * simState.physicsConfig.simSpeed
      : stepRequested
        ? (1 / 60) * simState.physicsConfig.simSpeed
        : 0;

    let activeTargetAngles = robotState.targetAngles;
    let shouldSyncClipToStore = false;

    if (simState.isClipPlaying && !wasClipPlayingRef.current) {
      clipPlaybackTimeRef.current = simState.playbackTime;
    }
    wasClipPlayingRef.current = simState.isClipPlaying;

    if (activeDt > 0 && !simState.emergencyStopped) {
      simTimeAccRef.current += activeDt;

      if (simState.isClipPlaying && simState.simulationMode === 'kinematic') {
        const clip = simState.motionClips.find((c) => c.id === simState.activeClipId);
        if (clip) {
          let nextT = clipPlaybackTimeRef.current + activeDt;
          if (nextT >= clip.duration) {
            if (simState.playbackLoop) {
              nextT = nextT % clip.duration;
            } else {
              nextT = clip.duration;
              simState.setClipPlaying(false);
              shouldSyncClipToStore = true;
            }
          }
          clipPlaybackTimeRef.current = nextT;
          activeTargetAngles = controller.sampleClipAt(clip, nextT);
        }
      }

      if (simState.isRecordingClip) {
        simState.appendRecordedSample(liveFrameState.measuredAngles);
      }
    }

    if (simState.isPlaying || stepRequested) {
      const nowMs = performance.now();
      if (physicsWallClockRef.current === 0) {
        physicsWallClockRef.current = nowMs;
      }
      const wallElapsedSec = (nowMs - physicsWallClockRef.current) / 1000;
      if (wallElapsedSec > 1.2) {
        // Ignore single-frame stall windows caused by modal/screenshot pauses
        lastRapierStepRef.current = liveFrameState.rapierStepCount;
        physicsWallClockRef.current = nowMs;
      } else if (wallElapsedSec >= 0.45) {
        const deltaSteps = liveFrameState.rapierStepCount - lastRapierStepRef.current;
        lastRapierStepRef.current = liveFrameState.rapierStepCount;
        liveFrameState.physicsHz = Math.min(120, Math.round(deltaSteps / wallElapsedSec));
        physicsWallClockRef.current = nowMs;
      }
    } else {
      lastRapierStepRef.current = liveFrameState.rapierStepCount;
      physicsWallClockRef.current = performance.now();
      liveFrameState.physicsHz = 0;
    }

    stepLocomotionFrame(dt);
    stepManipulationFrame(dt);
    stepMissionQueueFrame(dt);

    // Active head camera object tracking when enabled in Vision Lab
    if (visionCfg.trackingTargetId && simState.simulationMode === 'kinematic' && !simState.isClipPlaying && !simState.emergencyStopped) {
      const tracked = getLivePlaygroundObjects(simState.playgroundObjects).find(
        (o) => o.id === visionCfg.trackingTargetId,
      );
      if (tracked) {
        const cam = liveFrameState.endEffectors.headCamera;
        const dx = tracked.position[0] - cam[0];
        const dy = tracked.position[1] - cam[1];
        const dz = Math.max(0.15, tracked.position[2] - cam[2]);
        const yaw = clampJointAngle('j_neck_yaw', Math.atan2(dx, dz));
        const pitch = clampJointAngle('j_neck_pitch', -Math.atan2(dy, dz) * 0.65);
        const curAngles = useRobotStore.getState().targetAngles;
        if (
          Math.abs((curAngles['j_neck_yaw'] ?? 0) - yaw) > 0.008 ||
          Math.abs((curAngles['j_neck_pitch'] ?? 0) - pitch) > 0.008
        ) {
          useRobotStore.getState().setPose({ ...curAngles, j_neck_yaw: yaw, j_neck_pitch: pitch });
        }
      }
    }

    const latestRobotState = useRobotStore.getState();
    if (!simState.isClipPlaying) {
      activeTargetAngles = latestRobotState.targetAngles;
    }

    controller.stepJoints(
      dt,
      simState.simulationMode,
      activeTargetAngles,
      latestRobotState.selectedComponentId,
      {
        emergencyStopped: simState.emergencyStopped,
        motorStrengths: latestRobotState.motorStrengths,
        jointDampings: latestRobotState.jointDampings,
        playgroundObjects: simState.playgroundObjects,
      },
    );

    const captureNow = captureFrameTrigger !== lastCaptureNonceRef.current;
    visionTimerRef.current += dt;
    if (
      captureNow ||
      ((activeModule === 'vision' || showcaseActive) && visionTimerRef.current >= 0.22)
    ) {
      visionTimerRef.current = 0;
      const url = controller.renderHeadCamera(
        state.gl,
        state.scene,
        visionCfg.width,
        visionCfg.height,
        visionCfg.fov,
        visionCfg.mode,
        simState.playgroundObjects,
      );
      if (captureNow) {
        lastCaptureNonceRef.current = captureFrameTrigger;
        if (url) {
          liveFrameState.lastCapturedFrameDataUrl = url;
          useUiStore.getState().setCapturedFrameUrl(url);
          useTelemetryStore.getState().logEvent('success', 'VISION', 'Captured head camera frame.');
        }
      }
    }

    telemetryTimerRef.current += dt;
    if (telemetryTimerRef.current >= 0.1 || shouldSyncClipToStore) {
      telemetryTimerRef.current = 0;
      if (simTimeAccRef.current > 0) {
        simState.advanceSimTime(simTimeAccRef.current);
        simTimeAccRef.current = 0;
      }
      if (simState.isClipPlaying || shouldSyncClipToStore) {
        simState.setPlaybackTime(clipPlaybackTimeRef.current);
        robotState.setPose(activeTargetAngles);
      }
      const selJointId = robotState.selectedJointId;
      const selDef = JOINT_MAP[selJointId];
      const selTargetRad = activeTargetAngles[selJointId] ?? selDef?.defaultAngle ?? 0;
      const selMeasuredRad = liveFrameState.measuredAngles[selJointId] ?? selDef?.defaultAngle ?? 0;
      const selVelRad = liveFrameState.jointVelocities[selJointId] ?? 0;
      const selAngleDeg = (selMeasuredRad * 180) / Math.PI;
      const selVelDeg = (selVelRad * 180) / Math.PI;
      const selStrength =
        (robotState.motorStrengths[selJointId] ?? selDef?.defaultMotorStrength ?? 80) *
        (simState.simulationMode === 'dynamic' ? simState.physicsConfig.motorStrength : 1);
      const selDamping =
        (robotState.jointDampings[selJointId] ?? selDef?.defaultDamping ?? 5) *
        (simState.simulationMode === 'dynamic' ? simState.physicsConfig.jointDamping : 1);
      const selTorqueNm = estimateJointPdTorqueNm(
        selTargetRad,
        selMeasuredRad,
        selVelRad,
        selStrength,
        selDamping,
        simState.emergencyStopped,
      );
      const st = liveFrameState.stability;
      const ee = liveFrameState.endEffectors;

      useTelemetryStore.getState().pushSample({
        timestamp: Date.now(),
        simTime: simState.simTime,
        fps: liveFrameState.fps,
        physicsHz: liveFrameState.physicsHz,
        comX: st.comWorld[0],
        comY: st.comWorld[1],
        comZ: st.comWorld[2],
        rightHandX: ee.rightHand[0],
        rightHandY: ee.rightHand[1],
        rightHandZ: ee.rightHand[2],
        ikTargetErrorMeters: robotState.ik.enabled ? robotState.ik.lastErrorMeters : null,
        activeJointAngleDeg: selAngleDeg,
        activeJointVelocityDeg: selVelDeg,
        activeJointTorqueEstNm: selTorqueNm,
        bodyPitchDeg: st.bodyOrientationDeg[0],
        bodyRollDeg: st.bodyOrientationDeg[2],
        leftFootContact: st.leftFootContact,
        rightFootContact: st.rightFootContact,
        staticallyStable: st.isStaticallyStable,
      });
    }
  });

  const selectedSpec = selectedComponentId ? COMPONENT_MAP[selectedComponentId] : null;
  const showCallout = (showLabels || (activeModule === 'anatomy' && explodedFactor > 0.2)) && selectedSpec;

  return (
    <group
      name="aura_mk02_viewport_wrapper"
      onClick={(e) => {
        e.stopPropagation();
        let cur: typeof e.object | null = e.object;
        while (cur && !COMPONENT_MAP[cur.name]) {
          cur = cur.parent;
        }
        if (!cur) return;
        const comp = COMPONENT_MAP[cur.name];
        if (comp) {
          useRobotStore.getState().selectComponent(comp.id);
          const mappedJoint = LINK_TO_PRIMARY_JOINT[comp.linkId];
          if (mappedJoint && JOINT_MAP[mappedJoint]) {
            useRobotStore.getState().selectJoint(mappedJoint);
          }
          useTelemetryStore.getState().logEvent('info', 'INSPECT', `Selected ${comp.label} (${comp.id})`);
        }
      }}
    >
      <primitive object={controller.rootGroup} />
      <primitive object={controller.explosionLines} />
      <primitive object={controller.labelAnchor}>
        {showCallout && (
          <Html center distanceFactor={2.6}>
            <div className="pointer-events-none whitespace-nowrap rounded border border-[#76E34D]/60 bg-[#090B0D]/90 px-2 py-0.5 font-mono text-[10px] text-[#F2F4F5] shadow">
              <span className="text-[#76E34D]">{selectedSpec.category}</span> · {selectedSpec.label}
            </div>
          </Html>
        )}
      </primitive>
    </group>
  );
}
