"""Recovery of a hand that stopped following the sequence — rclpy-free.

The hand driver's ``fault_reset`` service has the hand clear its motor driver
errors and home by itself. For about 20 s it may be silent, and what it
reports is not its pose. ``FaultRecovery`` takes the run through it:

    CONFIRM → DAMPING → RESET → RETURN → TRACKING → SEED → back

A hand also stops following when somebody sets another ``mode`` to let it go,
and the last read may be older than that. So the recovery starts only on a
``mode`` tracking that was asked for after the hand was missed.

The controller then goes to ``mode`` damping: its command then follows the
measured pose and goals are refused, so nothing pulls the hand to where it was
before. Once the driver says the hand has homed and a joint sample newer than
that answer is in, ``mode`` tracking makes the controller start from the
measured pose, and the run can send step 1.

A recovery that fails ends the run. A pending mode change may still apply.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
from typing import Protocol

from .readiness import DAMPING, TRACKING, Observation

MODE_TIMEOUT_S = 1.0
# Until a read of ``mode`` asked for after the miss is in: one period, one lost answer.
CONFIRM_TIMEOUT_S = 3.0
# The driver permits up to 60 s for completion, plus 2 s for telemetry,
# rejoining and its reply slack. Leave 1 s for service delivery.
ANSWER_TIMEOUT_S = 63.0
# From the driver's success to a new joint sample over an up link.
RETURN_TIMEOUT_S = 2.0
# After ``mode`` tracking is set: the controller takes the measured pose on its
# next tick and silently refuses a goal that comes before.
SEED_S = 0.2
SEED_TIMEOUT_S = 2.0

# Step 1 after a recovery takes at least this long: it starts at the homed pose.
MIN_FIRST_MOVE_S = 1.0

RECOVERING = "recovering"
BACK = "back"
FAILED = "failed"

LEFT_DAMPING = "the controller is left in mode damping, restart the bring-up before the next run"
MODE_UNKNOWN = "the controller mode is uncertain and a mode change may still apply; verify it"
LEFT_TRACKING = "the controller last confirmed mode tracking; verify it before the next run"

MAX_RECORDS = 50


class RecoveryIo(Protocol):
    """The part of ``orchestrator.Io`` a recovery uses. A start or set that
    returns None: the service is not there."""

    def set_mode(self, mode: str) -> object | None: ...
    def mode_result(self, handle: object) -> bool | None: ...
    def drop_mode(self, handle: object) -> None: ...
    def start_fault_reset(self) -> object | None: ...
    def fault_reset_result(self, handle: object) -> tuple[bool, str] | None: ...
    def drop_fault_reset(self, handle: object) -> None: ...


@dataclass
class FaultRecord:
    number: int  # 1-based, over the run
    time: str
    cycle: int  # 1-based, the pass it interrupted
    step: int  # 1-based
    preset: str
    reason: str
    ok: bool = False
    seconds: float = 0.0
    result: str = ""


@dataclass
class FaultResetStats:
    limit: int  # recoveries allowed in a row
    count: int = 0  # recoveries begun; = ok + failed + the one in progress
    ok: int = 0
    failed: int = 0
    records: list[FaultRecord] = field(default_factory=list)

    def text(self) -> str:
        return f"{self.count} fault reset(s): {self.ok} ok, {self.failed} failed"

    def begin(self, **where) -> FaultRecord:
        self.count += 1
        record = FaultRecord(number=self.count, **where)
        self.records = [*self.records, record][-MAX_RECORDS:]
        return record

    def end(self, ok: bool, seconds: float, result: str) -> None:
        record = self.records[-1]
        record.ok, record.seconds, record.result = ok, round(seconds, 1), result
        self.ok += ok
        self.failed += not ok

    def summary(self) -> dict:
        return asdict(self)


class FaultRecovery:
    """One recovery. Feed it every tick; ``close`` it when the run ends first."""

    def __init__(self, io: RecoveryIo, now: float, link_required: bool) -> None:
        self._io, self._link_required = io, link_required
        self.started = now
        self.message = ""  # the driver's answer
        self.failure = ""
        self.asked = False  # the fault reset has been asked for
        self._mode_handle: object | None = None
        self._reset_handle: object | None = None
        self._confirmed_mode: str | None = None
        self._mode_pending = False
        self._state = self._confirm
        self._since = now  # when the current state was entered

    def mode_status(self) -> str:
        """Report only a confirmed mode when no mode change is outstanding."""
        if self._mode_pending or self._confirmed_mode is None:
            return MODE_UNKNOWN
        return LEFT_DAMPING if self._confirmed_mode == DAMPING else LEFT_TRACKING

    def feed(self, now: float, obs: Observation) -> str:
        """RECOVERING, BACK or FAILED (``failure`` says why)."""
        return self._state(now, obs)

    def close(self) -> None:
        """Forget the answers still awaited."""
        if self._mode_handle is not None:
            self._io.drop_mode(self._mode_handle)
        if self._reset_handle is not None:
            self._io.drop_fault_reset(self._reset_handle)
        self._mode_handle = self._reset_handle = None

    # ── States ───────────────────────────────────────────────────────────────

    def _confirm(self, now: float, obs: Observation) -> str:
        if obs.mode_age is None or now - obs.mode_age <= self._since:
            if now - self._since <= CONFIRM_TIMEOUT_S:
                return RECOVERING
            return self._fail(
                "the controller's mode could not be read — no fault reset was asked for"
            )
        if obs.mode != TRACKING:
            return self._fail(
                f"the controller is in mode '{obs.mode}', which this run did not set — "
                "no fault reset was asked for"
            )
        self._mode_handle = self._io.set_mode(DAMPING)
        self._mode_pending = self._mode_handle is not None
        return self._go(self._damping, now)

    def _damping(self, now: float, obs: Observation) -> str:
        if problem := self._mode_set(DAMPING, now):
            return self._fail(f"{problem} — no fault reset was asked for")
        if self._mode_handle is not None:
            return RECOVERING
        self._reset_handle = self._io.start_fault_reset()
        if self._reset_handle is None:
            return self._fail(
                "the hand driver's fault_reset service is gone — no fault reset was asked for, "
                f"{LEFT_DAMPING}"
            )
        self.asked = True
        return self._go(self._reset, now)

    def _reset(self, now: float, obs: Observation) -> str:
        result = self._io.fault_reset_result(self._reset_handle)
        if result is None:
            if now - self._since <= ANSWER_TIMEOUT_S:
                return RECOVERING
            return self._fail(
                f"the hand driver did not answer within {ANSWER_TIMEOUT_S:.0f} s; "
                f"the hand may still be homing — {LEFT_DAMPING}"
            )
        self._reset_handle = None
        success, self.message = result
        if not success:
            return self._fail(
                f"{self.message or 'no reason given'}; the hand may still be homing — "
                f"{LEFT_DAMPING}"
            )
        return self._go(self._return, now)

    def _return(self, now: float, obs: Observation) -> str:
        missing = ""
        if self._link_required and obs.link is not True:
            missing = "the hand link is still down"
        elif not self._new_sample(now, obs):
            missing = "no new hand joint_states"
        if missing:
            if now - self._since <= RETURN_TIMEOUT_S:
                return RECOVERING
            return self._fail(f"{missing} {RETURN_TIMEOUT_S:.1f} s after homing — {LEFT_DAMPING}")
        self._mode_handle = self._io.set_mode(TRACKING)
        self._mode_pending = self._mode_handle is not None
        return self._go(self._tracking, now)

    def _tracking(self, now: float, obs: Observation) -> str:
        if problem := self._mode_set(TRACKING, now):
            return self._fail(f"{problem} — {self.mode_status()}")
        if self._mode_handle is not None:
            return RECOVERING
        return self._go(self._seed, now)

    def _seed(self, now: float, obs: Observation) -> str:
        if now - self._since < SEED_S:
            return RECOVERING
        if obs.mode == TRACKING and self._new_sample(now, obs):
            return BACK
        if now - self._since <= SEED_TIMEOUT_S:
            return RECOVERING
        return self._fail(
            f"the controller's mode reads '{obs.mode}' after {TRACKING} was set — "
            f"{self.mode_status()}"
        )

    # ── Internals ────────────────────────────────────────────────────────────

    def _new_sample(self, now: float, obs: Observation) -> bool:
        """A joint sample newer than the current state."""
        return obs.joint_age is not None and now - obs.joint_age > self._since

    def _mode_set(self, mode: str, now: float) -> str:
        """Why the mode set failed ("" = done, or still awaited while
        ``_mode_handle`` is kept)."""
        if self._mode_handle is None:
            return f"the controller's parameter service is not available for mode '{mode}'"
        result = self._io.mode_result(self._mode_handle)
        if result is None:
            if now - self._since <= MODE_TIMEOUT_S:
                return ""
            return (
                f"mode '{mode}' set unanswered after {MODE_TIMEOUT_S:.1f} s (it may still apply)"
            )
        self._mode_handle = None
        self._mode_pending = False
        if result:
            self._confirmed_mode = mode
        return "" if result else f"mode '{mode}' was refused"

    def _go(self, state, now: float) -> str:
        self._state, self._since = state, now
        return RECOVERING

    def _fail(self, reason: str) -> str:
        self.failure = reason
        self.close()
        return FAILED
