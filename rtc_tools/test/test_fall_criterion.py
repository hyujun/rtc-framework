"""The one definition of a fall (rtc_tools.analysis.fall_criterion's docstring)."""

import argparse
import math

import numpy as np
import pytest

from rtc_tools.analysis.fall_criterion import (
    FALL_DROP_M,
    FALL_TILT_RAD,
    FallCriterion,
    add_arguments,
    from_args,
)

EVERY_SWITCH = [
    FallCriterion(tilt, drop) for tilt in (FALL_TILT_RAD, None) for drop in (FALL_DROP_M, None)
]


def test_either_condition_alone_is_a_fall():
    fall = FallCriterion(tilt_rad=1.0, drop_m=0.3)
    drop = np.array([0.0, 0.29, 0.31, 0.0, 0.31])
    tilt = np.array([0.0, 0.99, 0.0, 1.01, 1.01])
    assert fall.fell(drop, tilt).tolist() == [False, False, True, True, True]
    assert [bool(fall.fell(d, a)) for d, a in zip(drop, tilt, strict=True)] == [
        False, False, True, True, True,
    ]  # fmt: skip


def test_a_condition_left_out_does_not_judge():
    assert not FallCriterion(tilt_rad=None, drop_m=0.3).fell(0.0, math.pi)
    assert FallCriterion(tilt_rad=None, drop_m=0.3).fell(0.31, 0.0)
    assert not FallCriterion(tilt_rad=1.0, drop_m=None).fell(1.0, 0.0)
    assert FallCriterion(tilt_rad=1.0, drop_m=None).fell(0.0, 1.01)


def test_without_a_condition_there_is_no_verdict():
    off = FallCriterion(tilt_rad=None, drop_m=None)
    assert off.judged is False
    with pytest.raises(ValueError, match="not judged"):
        off.fell(1.0, math.pi)


@pytest.mark.parametrize("fall", EVERY_SWITCH)
def test_the_runner_the_recorder_and_the_judge_hold_one_criterion(fall):
    # run_arms passes the flags on to the recorder and records the criterion for the judge.
    parser = argparse.ArgumentParser()
    add_arguments(parser)
    assert from_args(parser.parse_args(fall.to_args())) == fall
    assert FallCriterion.from_record(fall.to_record()) == fall


@pytest.mark.parametrize(
    "record",
    [{"tilt_rad": 1.0}, {"tilt_rad": math.nan, "drop_m": 0.3}, {"tilt_rad": 0.0, "drop_m": 0.3}],
)
def test_a_record_that_is_not_a_criterion_is_refused(record):
    with pytest.raises(ValueError, match="fall criterion"):
        FallCriterion.from_record(record)
