import { describe, expect, it } from 'vitest';
import { AURA_MK02_METADATA, COMPONENT_SPECS, LINK_MASS_SPECS } from '@/robotics/model/robotSpec';
import { JOINT_DEFINITIONS } from '@/robotics/joints/jointConfig';
import assetManifest from '../../public/models/asset-manifest.json';

describe('MK-09 Digital Twin & Mechanical Consistency', () => {
  it('maintains 35-DOF joint specification and nominal 65 kg mass', () => {
    expect(JOINT_DEFINITIONS.length).toBe(35);
    expect(AURA_MK02_METADATA.totalDofCount).toBe(35);
    expect(COMPONENT_SPECS.length).toBeGreaterThan(20);
    const totalMass = LINK_MASS_SPECS.reduce((sum, l) => sum + l.conceptualMassKg, 0);
    expect(totalMass).toBeGreaterThan(55);
    expect(totalMass).toBeLessThan(75);
  });

  it('includes binary STL hand CAD mesh metadata in asset manifest', () => {
    const handEntry = assetManifest.assets.find((a) => a.id === 'aura-hand-assembly');
    expect(handEntry).toBeDefined();
    expect(handEntry?.openClearanceMeters).toBeGreaterThanOrEqual(0.11);
    expect(handEntry?.triangleCount).toBe(144);
  });
});
