"""
MK-11 Section 8: Centralized Controller Coordinator & Ownership Arbitration.
Prevents multiple controllers (low-level runner balance, WBC, IK, grip-force, E-stop)
from issuing conflicting commands to the same joints.
"""

from __future__ import annotations

from typing import Any, Dict, Optional

from backend.simulation.mujoco_runner import AuraSimulationRunner, JOINT_IDS, JOINT_LIMITS, NEUTRAL_POSE


class ControllerCoordinator:
    def __init__(self) -> None:
        self.emergency_stopped: bool = False
        self.last_owners: Dict[str, str] = {}
        self.last_saturation_count: int = 0

    def reset(self) -> None:
        self.emergency_stopped = False
        self.last_owners = {}
        self.last_saturation_count = 0

    def trigger_emergency_stop(self, runner: AuraSimulationRunner) -> None:
        self.emergency_stopped = True
        runner.balance_enabled = False
        runner.set_targets(dict(runner.angles))

    def apply_arbitrated_command(
        self,
        runner: AuraSimulationRunner,
        wbc_targets: Optional[Dict[str, float]] = None,
        arm_ik_targets: Optional[Dict[str, float]] = None,
        grip_targets: Optional[Dict[str, float]] = None,
        use_low_level_runner_balance: bool = False,
    ) -> Dict[str, Any]:
        # Arbitration Rule 1: Emergency Stop overrides all controllers
        if self.emergency_stopped:
            runner.balance_enabled = False
            hold = dict(runner.angles)
            runner.set_targets(hold)
            return {"owner": "EMERGENCY_STOP", "saturationCount": 0}

        # Arbitration Rule 2: Never run low-level runner balance simultaneously with WBC
        runner.balance_enabled = bool(use_low_level_runner_balance and wbc_targets is None)
        if not runner.balance_enabled:
            runner.balance_target_xy = None

        cmd = dict(NEUTRAL_POSE)
        owners: Dict[str, str] = {jid: "NEUTRAL" for jid in JOINT_IDS}

        if wbc_targets:
            for jid, val in wbc_targets.items():
                if jid in cmd:
                    cmd[jid] = val
                    owners[jid] = "ID_WBC"

        if arm_ik_targets:
            for jid, val in arm_ik_targets.items():
                if "_shoulder_" in jid or "_elbow_" in jid or "_forearm_" in jid or "_wrist_" in jid or jid == "j_waist_yaw":
                    cmd[jid] = val
                    owners[jid] = "ARM_IK"

        if grip_targets:
            for jid, val in grip_targets.items():
                if "_fingers_" in jid or "_thumb_" in jid:
                    cmd[jid] = val
                    owners[jid] = "GRIP_FORCE"

        sat = 0
        for jid, val in cmd.items():
            lo, hi = JOINT_LIMITS[jid]
            clamped = max(lo, min(hi, float(val)))
            if abs(clamped - float(val)) > 1e-6:
                sat += 1
            cmd[jid] = clamped

        runner.set_targets(cmd)
        self.last_owners = owners
        self.last_saturation_count = sat
        return {"ownerSummary": {"idWbc": sum(1 for v in owners.values() if v == "ID_WBC"), "armIk": sum(1 for v in owners.values() if v == "ARM_IK")}, "saturationCount": sat}
