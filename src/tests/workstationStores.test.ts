import { describe, expect, it } from 'vitest';
import { useRobotStore } from '@/stores/useRobotStore';
import { useSimulationStore } from '@/stores/useSimulationStore';
import { COMPONENT_SPECS } from '@/robotics/model/robotSpec';

describe('Workstation Stores: Anatomy Explosion, Mode Switching & Simulation State', () => {
  it('clamps exploded view factor cleanly and restores exact 0 on reset', () => {
    const store = useRobotStore.getState();
    store.setExplodedFactor(0.85);
    expect(useRobotStore.getState().explodedFactor).toBeCloseTo(0.85);
    store.setExplodedFactor(2.0);
    expect(useRobotStore.getState().explodedFactor).toBe(1);
    store.setExplodedFactor(0);
    expect(useRobotStore.getState().explodedFactor).toBe(0);
    expect(COMPONENT_SPECS.length).toBeGreaterThanOrEqual(73);
  });

  it('supports pause, step, emergency stop, and physics mode reset safely', () => {
    const sim = useSimulationStore.getState();
    sim.resetSimulation();
    expect(useSimulationStore.getState().isPlaying).toBe(true);

    sim.togglePlay();
    expect(useSimulationStore.getState().isPlaying).toBe(false);

    const prevTime = useSimulationStore.getState().simTime;
    sim.stepSimulation(1 / 60);
    expect(useSimulationStore.getState().simTime).toBeGreaterThan(prevTime);

    sim.emergencyStop();
    expect(useSimulationStore.getState().emergencyStopped).toBe(true);
    expect(useSimulationStore.getState().isPlaying).toBe(false);

    const prevNonce = useSimulationStore.getState().physicsResetNonce;
    sim.setSimulationMode('dynamic');
    expect(useSimulationStore.getState().simulationMode).toBe('dynamic');
    expect(useSimulationStore.getState().physicsResetNonce).toBe(prevNonce + 1);

    sim.resetSimulation();
    expect(useSimulationStore.getState().emergencyStopped).toBe(false);
    expect(useSimulationStore.getState().simTime).toBe(0);
  });

  it('supports updating playground object mass and toggling keyframe easing cleanly', () => {
    const sim = useSimulationStore.getState();
    sim.updatePlaygroundObjectMass('obj_red_cube', 4.5);
    const updatedCube = useSimulationStore
      .getState()
      .playgroundObjects.find((o) => o.id === 'obj_red_cube');
    expect(updatedCube?.massKg).toBe(4.5);

    const clip = useSimulationStore.getState().motionClips.find((c) => c.id === sim.activeClipId)!;
    const kf = clip.keyframes[0]!;
    const before = kf.easing;
    sim.toggleKeyframeEasing(kf.id);
    const afterClip = useSimulationStore
      .getState()
      .motionClips.find((c) => c.id === sim.activeClipId)!;
    expect(afterClip.keyframes[0]!.easing).toBe(before === 'smooth' ? 'linear' : 'smooth');
  });
});
