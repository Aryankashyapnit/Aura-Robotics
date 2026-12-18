"""
MK-11 Section 4: Explicit Contact-Aware Locomotion Finite-State Machine (FSM).
Implements all 12 required states with entry/exit conditions, contact hysteresis,
debounce, min/max duration, timeouts, and failure recovery.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Dict, Literal

LocomotionState = Literal[
    "DOUBLE_SUPPORT",
    "WEIGHT_TRANSFER",
    "SWING_FOOT_UNLOAD",
    "TOE_OFF",
    "SINGLE_SUPPORT",
    "SWING",
    "PRE_LANDING",
    "TOUCHDOWN",
    "IMPACT_SETTLING",
    "LOAD_TRANSFER",
    "DOUBLE_SUPPORT_RECOVERY",
    "EMERGENCY_STOP",
]


@dataclass(frozen=True)
class StateSpec:
    min_s: float
    max_s: float
    required_contact: str  # "double", "stance_only", "any"


STATE_SPECS: Dict[LocomotionState, StateSpec] = {
    "DOUBLE_SUPPORT": StateSpec(0.10, 10.0, "double"),
    "WEIGHT_TRANSFER": StateSpec(0.30, 2.0, "double"),
    "SWING_FOOT_UNLOAD": StateSpec(0.10, 1.0, "any"),
    "TOE_OFF": StateSpec(0.05, 0.35, "stance_only"),
    "SINGLE_SUPPORT": StateSpec(0.10, 4.0, "stance_only"),
    "SWING": StateSpec(0.15, 1.2, "stance_only"),
    "PRE_LANDING": StateSpec(0.08, 0.6, "stance_only"),
    "TOUCHDOWN": StateSpec(0.04, 0.5, "any"),
    "IMPACT_SETTLING": StateSpec(0.10, 0.8, "double"),
    "LOAD_TRANSFER": StateSpec(0.20, 1.5, "double"),
    "DOUBLE_SUPPORT_RECOVERY": StateSpec(0.15, 2.0, "double"),
    "EMERGENCY_STOP": StateSpec(0.0, 999.0, "any"),
}


class ContactAwareLocomotionFSM:
    def __init__(self, debounce_ticks: int = 3, contact_on_n: float = 18.0, contact_off_n: float = 8.0) -> None:
        self.debounce_ticks = debounce_ticks
        self.contact_on_n = contact_on_n
        self.contact_off_n = contact_off_n
        self.state: LocomotionState = "DOUBLE_SUPPORT"
        self.state_elapsed_s: float = 0.0
        self.stance_leg: Literal["left", "right"] = "left"
        self._l_contact = True
        self._r_contact = True
        self._l_deb = 0
        self._r_deb = 0
        self.history: list[str] = []

    def reset(self) -> None:
        self.state = "DOUBLE_SUPPORT"
        self.state_elapsed_s = 0.0
        self.stance_leg = "left"
        self._l_contact = True
        self._r_contact = True
        self._l_deb = 0
        self._r_deb = 0
        self.history = ["DOUBLE_SUPPORT"]

    def _update_hysteresis(self, fn: float, current: bool, counter: int) -> tuple[bool, int]:
        if current and fn < self.contact_off_n:
            counter += 1
            if counter >= self.debounce_ticks:
                return False, 0
        elif (not current) and fn > self.contact_on_n:
            counter += 1
            if counter >= self.debounce_ticks:
                return True, 0
        else:
            counter = 0
        return current, counter

    def transition(self, next_state: LocomotionState) -> None:
        if next_state != self.state:
            self.state = next_state
            self.state_elapsed_s = 0.0
            self.history.append(next_state)

    def emergency_stop(self) -> None:
        self.transition("EMERGENCY_STOP")

    def step(self, state_est: Dict[str, Any], dt: float, want_step: bool = False, hold_sls_s: float = 0.0) -> Dict[str, Any]:
        self.state_elapsed_s += dt
        grf = state_est["groundReactionForcesN"]
        self._l_contact, self._l_deb = self._update_hysteresis(float(grf["left"]), self._l_contact, self._l_deb)
        self._r_contact, self._r_deb = self._update_hysteresis(float(grf["right"]), self._r_contact, self._r_deb)

        swing_leg = "right" if self.stance_leg == "left" else "left"
        swing_fn = float(grf[swing_leg])
        swing_contact = self._r_contact if self.stance_leg == "left" else self._l_contact
        spec = STATE_SPECS[self.state]

        # Timeout guard -> safe recovery
        if self.state not in ("DOUBLE_SUPPORT", "EMERGENCY_STOP") and self.state_elapsed_s > spec.max_s:
            self.transition("DOUBLE_SUPPORT_RECOVERY")

        if self.state == "DOUBLE_SUPPORT" and want_step and self.state_elapsed_s >= spec.min_s:
            self.transition("WEIGHT_TRANSFER")
        elif self.state == "WEIGHT_TRANSFER":
            com_x = float(state_est["groundTruth"]["comPosMjcf"][0])
            st_x = float(state_est["footLocationsMjcf"][self.stance_leg][0])
            if self.state_elapsed_s >= spec.min_s and (abs(com_x - st_x) < 0.032 or self.state_elapsed_s >= 0.85):
                self.transition("SWING_FOOT_UNLOAD")
        elif self.state == "SWING_FOOT_UNLOAD":
            if self.state_elapsed_s >= spec.min_s and (swing_fn < 35.0 or self.state_elapsed_s >= 0.35):
                self.transition("TOE_OFF")
        elif self.state == "TOE_OFF":
            if self.state_elapsed_s >= spec.min_s:
                self.transition("SINGLE_SUPPORT" if hold_sls_s > 0.0 else "SWING")
        elif self.state == "SINGLE_SUPPORT":
            if self.state_elapsed_s >= max(spec.min_s, hold_sls_s):
                self.transition("PRE_LANDING")
        elif self.state == "SWING":
            if self.state_elapsed_s >= 0.35:
                self.transition("PRE_LANDING")
        elif self.state == "PRE_LANDING":
            if self.state_elapsed_s >= 0.25 or swing_contact:
                self.transition("TOUCHDOWN")
        elif self.state == "TOUCHDOWN":
            if swing_contact and self.state_elapsed_s >= spec.min_s:
                self.transition("IMPACT_SETTLING")
        elif self.state == "IMPACT_SETTLING":
            if self.state_elapsed_s >= spec.min_s:
                self.transition("LOAD_TRANSFER")
        elif self.state == "LOAD_TRANSFER":
            if self.state_elapsed_s >= 0.45:
                self.transition("DOUBLE_SUPPORT_RECOVERY")
        elif self.state == "DOUBLE_SUPPORT_RECOVERY":
            if self.state_elapsed_s >= 0.35 and self._l_contact and self._r_contact:
                self.transition("DOUBLE_SUPPORT")

        return {
            "state": self.state,
            "elapsedS": round(self.state_elapsed_s, 3),
            "stanceLeg": self.stance_leg,
            "swingLeg": swing_leg,
            "debouncedContacts": {"left": self._l_contact, "right": self._r_contact},
        }
