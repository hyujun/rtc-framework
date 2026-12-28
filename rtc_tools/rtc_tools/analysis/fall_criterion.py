"""What "the robot fell" means in a recording: the one definition every judge reads.

A robot has fallen when either condition holds at any sample:

* **tilt** — the angle between the base z axis and the world z axis is over
  :data:`FALL_TILT_RAD`,
* **height** — the base is more than :data:`FALL_DROP_M` under its standing
  height, over the support surface (:mod:`rtc_tools.analysis.stance_metrics`).

It says that the robot is down, not that it could no longer have recovered. A
latched fault is not a fall: a judge that ends a run on one counts it apart.
The controller's own limits (``fault.pose_guard.base_tilt_rad``: may the
reference latch at this pose) are another question and stay with the controller.

**Either condition can be off.** A task that bends the body to the floor or
leans on its arms moves the base far without falling, so a run says which
conditions judge it — when it is recorded, not when its result is read: the
runner writes :meth:`FallCriterion.to_record` beside the data and a judge takes
it back with :meth:`FallCriterion.from_record`. With both off a fall is **not
judged** — callers report ``None``, never "did not fall", so a gate that asks
for ``fallen is False`` does not pass on it.

The values are not options: a run can leave a condition out, not move it.
"""

from __future__ import annotations

import argparse
import math
from collections.abc import Mapping
from dataclasses import asdict, dataclass
from typing import Any

# Between what a walking humanoid came back from and where one that went down
# ended, on both counts, over the recorded pushed and terrain walks.
FALL_TILT_RAD = math.radians(60.0)
FALL_DROP_M = 0.30


@dataclass(frozen=True)
class FallCriterion:
    """The conditions a run is judged on; ``None`` = that condition is off."""

    tilt_rad: float | None = FALL_TILT_RAD
    drop_m: float | None = FALL_DROP_M

    def __post_init__(self) -> None:
        for name, value in asdict(self).items():
            if value is not None and not (math.isfinite(value) and value > 0.0):
                raise ValueError(f"fall criterion: {name} must be finite and > 0, got {value!r}")

    @property
    def judged(self) -> bool:
        """Whether any condition is on; without one there is no verdict."""
        return self.tilt_rad is not None or self.drop_m is not None

    def fell(self, drop_m: Any, tilt_rad: Any) -> Any:
        """Whether a sample is a fallen one, for scalars or (elementwise) numpy arrays:
        `drop_m` the base's height under its standing one over the support [m],
        `tilt_rad` its angle from vertical. ``ValueError`` when nothing is judged."""
        if self.tilt_rad is None and self.drop_m is None:
            raise ValueError("fall criterion: both conditions are off, a fall is not judged")
        if self.tilt_rad is None:
            return drop_m > self.drop_m
        if self.drop_m is None:
            return tilt_rad > self.tilt_rad
        return (drop_m > self.drop_m) | (tilt_rad > self.tilt_rad)

    def to_record(self) -> dict[str, float | None]:
        """For the run's own record (JSON); ``null`` = off."""
        return asdict(self)

    @classmethod
    def from_record(cls, record: Mapping[str, float | None] | None) -> FallCriterion:
        """The criterion a run recorded; the default for a run recorded before it was."""
        if record is None:
            return cls()
        if set(record) != {"tilt_rad", "drop_m"}:
            raise ValueError(f"fall criterion: expected tilt_rad and drop_m, got {sorted(record)}")
        return cls(**record)

    def to_args(self) -> list[str]:
        """The command-line flags (:func:`add_arguments`) that switch the same conditions off."""
        return [
            flag
            for flag, value in (
                ("--no-fall-tilt", self.tilt_rad),
                ("--no-fall-height", self.drop_m),
            )
            if value is None
        ]


def add_arguments(parser: argparse.ArgumentParser) -> None:
    """``--[no-]fall-tilt`` and ``--[no-]fall-height``, both on by default."""
    parser.add_argument(
        "--fall-tilt",
        action=argparse.BooleanOptionalAction,
        default=True,
        help=f"count a base tilted past {math.degrees(FALL_TILT_RAD):.0f} deg as a fall "
        "(off for a task that bends the body)",
    )
    parser.add_argument(
        "--fall-height",
        action=argparse.BooleanOptionalAction,
        default=True,
        help=f"count a base more than {FALL_DROP_M:.2f} m under its standing height as a fall "
        "(off for a task that squats deeper)",
    )


def from_args(args: argparse.Namespace) -> FallCriterion:
    """The criterion :func:`add_arguments`' flags ask for."""
    return FallCriterion(
        tilt_rad=FALL_TILT_RAD if args.fall_tilt else None,
        drop_m=FALL_DROP_M if args.fall_height else None,
    )
