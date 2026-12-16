import type { TelemetrySample } from '@/types/robotics';

export function formatTelemetryCsv(samples: TelemetrySample[]): string {
  const headers = [
    'timestamp',
    'simTime_s',
    'fps',
    'physicsHz',
    'comX_m',
    'comY_m',
    'comZ_m',
    'rightHandX_m',
    'rightHandY_m',
    'rightHandZ_m',
    'ikTargetError_m',
    'activeJointAngle_deg',
    'activeJointVelocity_deg_s',
    'activeJointTorqueEst_Nm',
    'bodyPitch_deg',
    'bodyRoll_deg',
    'leftFootContact',
    'rightFootContact',
    'staticallyStable',
  ];

  const rows = samples.map((s) =>
    [
      s.timestamp,
      s.simTime.toFixed(3),
      s.fps.toFixed(1),
      s.physicsHz.toFixed(1),
      s.comX.toFixed(4),
      s.comY.toFixed(4),
      s.comZ.toFixed(4),
      s.rightHandX.toFixed(4),
      s.rightHandY.toFixed(4),
      s.rightHandZ.toFixed(4),
      s.ikTargetErrorMeters === null ? 'N/A' : s.ikTargetErrorMeters.toFixed(4),
      s.activeJointAngleDeg.toFixed(2),
      s.activeJointVelocityDeg.toFixed(2),
      s.activeJointTorqueEstNm.toFixed(2),
      s.bodyPitchDeg.toFixed(2),
      s.bodyRollDeg.toFixed(2),
      s.leftFootContact,
      s.rightFootContact,
      s.staticallyStable,
    ].join(','),
  );

  return [headers.join(','), ...rows].join('\n');
}

export function triggerTextDownload(filename: string, content: string, mimeType: string): void {
  const blob = new Blob([content], { type: mimeType });
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url;
  a.download = filename;
  document.body.appendChild(a);
  a.click();
  document.body.removeChild(a);
  URL.revokeObjectURL(url);
}
