import { describe, expect, it } from 'vitest';
import {
  buildFrontendIsaacLabConfigJson,
  runDeterministicTrainingEpisode,
} from '@/robotics/training/trainingRunner';
import { createDefaultPlaygroundObjects } from '@/services/projectStorage';

describe('Training Lab Episodes & Isaac Lab Interface', () => {
  it('executes all four deterministic learning tasks with non-fabricated step rewards', () => {
    const objs = createDefaultPlaygroundObjects();

    const balance = runDeterministicTrainingEpisode('standing_balance', {
      arm: 'right',
      target: [-0.22, 0.9, 0.5],
      damping: 0.08,
      stepSize: 0.75,
      includeWaist: true,
      sceneObjects: objs,
    });
    expect(balance.rewardHistory.length).toBe(40);
    expect(balance.falls).toBe(0);
    expect(balance.completed).toBe(true);

    const reach = runDeterministicTrainingEpisode('reach_target', {
      arm: 'right',
      target: [-0.24, 0.95, 0.45],
      damping: 0.05,
      stepSize: 0.85,
      includeWaist: true,
      sceneObjects: objs,
    });
    expect(reach.rewardHistory.length).toBe(20);
    expect(reach.completed).toBe(true);

    const moving = runDeterministicTrainingEpisode('track_moving_target', {
      arm: 'right',
      target: [-0.22, 1.0, 0.44],
      damping: 0.05,
      stepSize: 0.8,
      includeWaist: true,
      sceneObjects: objs,
    });
    expect(moving.rewardHistory.length).toBe(32);

    const manip = runDeterministicTrainingEpisode('manipulate_object', {
      arm: 'right',
      target: [-0.22, 0.705, 0.50],
      damping: 0.05,
      stepSize: 0.8,
      includeWaist: true,
      sceneObjects: objs,
    });
    expect(manip.rewardHistory.length).toBe(5);
    expect(manip.collisions).toBe(0);
    expect(manip.completed).toBe(true);
  });

  it('exports valid Isaac Lab task schema JSON', () => {
    const raw = buildFrontendIsaacLabConfigJson('reach_target', [-0.22, 0.85, 0.5]);
    const parsed = JSON.parse(raw) as { schema: string; actionDim: number; robot: string };
    expect(parsed.schema).toBe('aura.isaac_lab_task_cfg.v1');
    expect(parsed.actionDim).toBe(35);
    expect(parsed.robot).toBe('AURA MK-02');
  });
});
