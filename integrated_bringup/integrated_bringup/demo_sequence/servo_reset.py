"""The servo reset between two loops of the sequence — rclpy-free.

The hand driver's ``servo_reset`` service switches every servo off and on again.
The run asks for it at the end of a loop, with the hand resting at the last step,
and holds step 1 back until ``ServoResetWindow`` says the hand is back: the
driver reported success, the link is up, and a joint sample newer than that
answer shows the pose the hand was left in. Anything else ends the run, or —
where the hand answered but did not come back (``recoverable``) — is left to the
fault recovery (``fault_recovery``).
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import asdict, dataclass

from .gates import worst_error
from .readiness import Observation

# The driver answers within its own 0.9 s budget (kServoResetBudgetS); the rest is margin.
ANSWER_TIMEOUT_S = 2.0
# From the driver's success to the hand measured back at the last step's pose.
SETTLE_TIMEOUT_S = 2.0

MAY_BE_OFF = "the servos may be OFF"

HOLDING = "holding"
BACK = "back"
FAILED = "failed"

# The driver's outcome for a hand that answered servo-on with an error.
ON_REJECTED = "on_rejected"


def message_fields(message: str) -> dict[str, str]:
    """The driver's ``key=value key=value`` answer; words without '=' are dropped."""
    return dict(word.split("=", 1) for word in message.split() if "=" in word)


def _number(fields: dict[str, str], key: str) -> float:
    try:
        value = float(fields.get(key, ""))
    except ValueError:
        return 0.0
    return value if math.isfinite(value) else 0.0


@dataclass
class ServoResetStats:
    every: int
    done: int = 0
    on_resends: int = 0  # servo-on frames sent beyond the first, over the run
    off_unconfirmed: int = 0  # resets that went on without the servo-off reply
    max_gap_ms: float = 0.0  # longest telemetry gap the driver reported
    failure: str = ""

    def add_answer(self, message: str) -> None:
        fields = message_fields(message)
        self.on_resends += max(int(_number(fields, "on_sends")) - 1, 0)
        self.off_unconfirmed += fields.get("off") == "unconfirmed"
        self.max_gap_ms = max(self.max_gap_ms, _number(fields, "max_gap_ms"))

    def summary(self) -> dict:
        return asdict(self)


@dataclass
class ServoResetWindow:
    """One reset, from the request to the hand being back. Feed it every tick."""

    handle: object
    started: float
    target_rad: Sequence[float]  # the last step's pose
    tolerance_rad: float
    names: Sequence[str]
    link_required: bool
    message: str = ""
    answered: float | None = None  # when the driver reported success
    failure: str = ""
    recoverable: bool = False  # of a failure: the hand talks, its motors do not follow

    def feed(self, now: float, obs: Observation, result: tuple[bool, str] | None) -> str:
        """HOLDING, BACK or FAILED (``failure`` says why). ``result`` is the
        driver's (success, message), None while it has not answered; it is not
        read any more once ``answered`` is set."""
        if self.answered is None:
            if result is None:
                if now - self.started <= ANSWER_TIMEOUT_S:
                    return HOLDING
                return self._fail(
                    f"the hand driver did not answer within {ANSWER_TIMEOUT_S:.1f} s — {MAY_BE_OFF}"
                )
            success, self.message = result
            if not success:
                self.recoverable = message_fields(self.message).get("outcome") == ON_REJECTED
                return self._fail(f"{self.message or 'no reason given'} — {MAY_BE_OFF}")
            self.answered = now
        if not (waiting := self._waiting_for(now, obs)):
            return BACK
        if now - self.answered <= SETTLE_TIMEOUT_S:
            return HOLDING
        return self._fail(f"{waiting} {SETTLE_TIMEOUT_S:.1f} s after the servos came back on")

    def _waiting_for(self, now: float, obs: Observation) -> str:
        """What still keeps step 1 back ("" = nothing)."""
        assert self.answered is not None
        self.recoverable = False
        if self.link_required and obs.link is not True:
            return "the hand link is still down"
        if obs.joint_age is None or now - obs.joint_age <= self.answered:
            return "no new hand joint_states"
        error, joint = worst_error(self.target_rad, obs.positions, self.names)
        self.recoverable = math.isfinite(error) and error > self.tolerance_rad
        if error > self.tolerance_rad:
            return (
                f"{joint or 'the hand'} is still {math.degrees(error):.1f} deg off the last pose"
            )
        return ""

    def _fail(self, reason: str) -> str:
        self.failure = reason
        return FAILED
