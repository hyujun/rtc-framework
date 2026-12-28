"""Stance metrics.

The module's whole job is to turn base + foot samples into four numbers, so
each fixture plants a KNOWN defect — one foot sliding, the base sagging, the
base rolling, a foot lifting — and checks that it, and only it, comes back. A
fixture whose answer is "some small number" would pass an implementation that
measured the wrong thing.
"""

import math

import pytest

from rtc_tools.analysis.fall_criterion import FallCriterion
from rtc_tools.analysis.stance_metrics import (
    Sample,
    columns,
    compute,
    from_row,
    read_csv,
    read_sim_t,
    support_height,
    support_reference,
    support_rise,
    tilt_rad,
    to_row,
    write_csv,
)

DT = 0.002
Z0 = 0.76
LOAD = 160.0


def standing(n, dt=DT, feet=((0.05, 0.12, 0.001), (0.05, -0.12, 0.001)), load=LOAD):
    """A robot that does not move at all."""
    return [
        Sample(
            t=i * dt,
            pos=(0.0, 0.0, Z0),
            quat=(1.0, 0.0, 0.0, 0.0),
            feet=feet,
            loads=(load, load),
        )
        for i in range(n)
    ]


def test_a_motionless_robot_measures_zero():
    m = compute(standing(5500), settle_s=1.0, force_threshold_n=5.0)
    assert m.stance_hold_s == pytest.approx(10.998 - 1.0, abs=1e-9)
    assert m.foot_slip_max == 0.0
    assert m.base_height_dev_max == 0.0
    assert m.base_tilt_max == 0.0
    assert m.steps_without_all_feet == 0
    assert m.num_feet == 2
    assert m.num_samples == 5500 - 500
    assert m.z_ref == Z0
    assert m.base_pos_drift_max == 0.0


def test_a_sliding_foot_is_slip_of_that_foot_alone():
    rows = standing(2000)
    # Left foot drifts 3 mm in x over the second half; the right one stays.
    for i in range(1000, 2000):
        s = rows[i]
        rows[i] = Sample(
            s.t,
            s.pos,
            s.quat,
            ((0.05 + 0.003 * (i - 999) / 1000, 0.12, 0.001), s.feet[1]),
            s.loads,
        )
    m = compute(rows, settle_s=1.0, force_threshold_n=5.0)
    assert m.foot_slip_max == pytest.approx(0.003, abs=1e-9)
    assert m.base_height_dev_max == 0.0 and m.base_tilt_max == 0.0


def test_the_settle_window_hides_a_transient_before_it():
    rows = standing(2000)
    # A 2 cm sag and a 1 cm foot shift in the first 0.5 s, then still — at the
    # shifted place: the slip reference is the window's FIRST sample.
    for i in range(250):
        s = rows[i]
        rows[i] = Sample(
            s.t, (0.0, 0.0, Z0 - 0.02), s.quat, ((0.04, 0.12, 0.001), s.feet[1]), s.loads
        )
    m = compute(rows, settle_s=1.0, force_threshold_n=5.0)
    assert m.foot_slip_max == 0.0
    assert m.base_height_dev_max == 0.0


def test_height_deviation_is_against_the_given_reference():
    rows = standing(1000)
    # Standing 7 mm under the keyframe height the whole time: a window-relative
    # reference reads 0, the keyframe reference reads 7 mm.
    rows = [Sample(s.t, (0.0, 0.0, Z0 - 0.007), s.quat, s.feet, s.loads) for s in rows]
    assert compute(rows, settle_s=0.5, force_threshold_n=5.0).base_height_dev_max == 0.0
    m = compute(rows, settle_s=0.5, force_threshold_n=5.0, z_ref=Z0)
    assert m.base_height_dev_max == pytest.approx(0.007, abs=1e-12)
    assert m.z_ref == Z0


def test_tilt_is_the_angle_of_the_body_z_axis():
    # A roll of 0.1 rad about x: quat (cos(0.05), sin(0.05), 0, 0).
    q = (math.cos(0.05), math.sin(0.05), 0.0, 0.0)
    assert tilt_rad(q) == pytest.approx(0.1, abs=1e-12)
    # A yaw leaves the z axis alone.
    assert tilt_rad((math.cos(0.4), 0.0, 0.0, math.sin(0.4))) == pytest.approx(0.0, abs=1e-12)
    rows = standing(1000)
    rows[700] = Sample(rows[700].t, rows[700].pos, q, rows[700].feet, rows[700].loads)
    m = compute(rows, settle_s=0.5, force_threshold_n=5.0)
    assert m.base_tilt_max == pytest.approx(0.1, abs=1e-12)


def test_base_drift_is_the_xy_excursion_of_the_base_alone():
    rows = standing(1000)
    # The base slides 4 mm in y while the feet stay — drift, not slip.
    for i in range(600, 1000):
        s = rows[i]
        rows[i] = Sample(s.t, (0.0, 0.004 * (i - 599) / 400, Z0), s.quat, s.feet, s.loads)
    m = compute(rows, settle_s=0.5, force_threshold_n=5.0)
    assert m.base_pos_drift_max == pytest.approx(0.004, abs=1e-12)
    assert m.foot_slip_max == 0.0
    # A vertical move is height, never drift.
    rows = [Sample(s.t, (0.0, 0.0, Z0 - 0.01), s.quat, s.feet, s.loads) for s in standing(1000)]
    assert compute(rows, settle_s=0.5, force_threshold_n=5.0, z_ref=Z0).base_pos_drift_max == 0.0


def test_a_robot_that_stays_up_has_not_fallen():
    m = compute(standing(1000), settle_s=0.5, force_threshold_n=5.0)
    assert m.fallen is False
    assert m.time_to_fall_s is None


def test_falling_is_dropping_past_the_height_or_tilting_past_the_angle():
    # Down past z_ref - 0.30 m at sample 800 (window opens at 250).
    rows = standing(1000)
    for i in range(800, 1000):
        s = rows[i]
        rows[i] = Sample(s.t, (0.0, 0.0, Z0 - 0.31), s.quat, s.feet, s.loads)
    m = compute(rows, settle_s=0.5, force_threshold_n=5.0, z_ref=Z0)
    assert m.fallen is True
    assert m.time_to_fall_s == pytest.approx((800 - 250) * DT, abs=1e-9)
    # 0.29 m down is a deep squat, not a fall.
    rows = [Sample(s.t, (0.0, 0.0, Z0 - 0.29), s.quat, s.feet, s.loads) for s in standing(1000)]
    assert compute(rows, settle_s=0.5, force_threshold_n=5.0, z_ref=Z0).fallen is False

    # Tilted past the angle (pitch about y) from sample 900; short of it is a lean.
    def pitched(deg):
        half = math.radians(deg) / 2.0
        q = (math.cos(half), 0.0, math.sin(half), 0.0)
        rows = standing(1000)
        return rows[:900] + [Sample(s.t, s.pos, q, s.feet, s.loads) for s in rows[900:]]

    m = compute(pitched(61.0), settle_s=0.5, force_threshold_n=5.0)
    assert m.fallen is True
    assert m.time_to_fall_s == pytest.approx((900 - 250) * DT, abs=1e-9)
    assert compute(pitched(37.0), settle_s=0.5, force_threshold_n=5.0).fallen is False
    # A condition left out does not judge, but what it would read is still measured.
    m = compute(
        pitched(61.0), settle_s=0.5, force_threshold_n=5.0, fall=FallCriterion(tilt_rad=None)
    )
    assert m.fallen is False and m.base_tilt_max == pytest.approx(math.radians(61.0))
    off = FallCriterion(tilt_rad=None, drop_m=None)
    m = compute(pitched(61.0), settle_s=0.5, force_threshold_n=5.0, fall=off)
    assert m.fallen is None and m.time_to_fall_s is None


def on_terrain(n, drop_of, sink_of=lambda i: 0.0, loads_of=lambda i: (LOAD, LOAD)):
    """A robot whose feet and base are `drop_of(i)` lower at sample i (the
    terrain under it), the base a further `sink_of(i)` lower over its feet."""
    return [
        Sample(
            t=i * DT,
            pos=(0.0, 0.0, Z0 - drop_of(i) - sink_of(i)),
            quat=(1.0, 0.0, 0.0, 0.0),
            feet=((0.05, 0.12, 0.001 - drop_of(i)), (0.05, -0.12, 0.001 - drop_of(i))),
            loads=loads_of(i),
        )
        for i in range(n)
    ]


def test_walking_down_a_slope_or_off_a_step_is_not_falling():
    # 4 m down a 5 deg slope: the base ends 0.35 m under where it started.
    slope = on_terrain(2000, lambda i: 4.0 * math.tan(math.radians(5.0)) * i / 1999)
    m = compute(slope, settle_s=0.5, force_threshold_n=5.0, z_ref=Z0)
    assert slope[-1].pos[2] < Z0 - 0.30 and m.fallen is False
    assert m.base_height_dev_max == pytest.approx(0.35, abs=1e-3)  # the world height, as before
    # Sinking 0.31 m over the feet on the same slope is a fall, at the sample it happens.
    sunk = on_terrain(
        2000,
        lambda i: 4.0 * math.tan(math.radians(5.0)) * i / 1999,
        lambda i: 0.31 if i >= 1500 else 0.0,
    )
    m = compute(sunk, settle_s=0.5, force_threshold_n=5.0, z_ref=Z0)
    assert m.fallen is True
    assert m.time_to_fall_s == pytest.approx((1500 - 250) * DT, abs=1e-9)
    # A 3 cm step down, and a part of the recording judged against the whole's start.
    step = on_terrain(2000, lambda i: 0.03 if i >= 1000 else 0.0, lambda i: 0.28)
    assert compute(step, settle_s=0.5, force_threshold_n=5.0, z_ref=Z0 + 0.0).fallen is False
    ref = support_reference(step, 5.0)
    tail = compute(step[1200:], settle_s=0.0, force_threshold_n=5.0, z_ref=Z0, support_ref=ref)
    assert tail.fallen is False
    # (Without the whole recording's reference the part counts the step as a fall.)
    assert compute(step[1200:], settle_s=0.0, force_threshold_n=5.0, z_ref=Z0).fallen is True
    # A fall that leaves one foot loaded, or none, is still a fall: the support
    # height is the loaded feet's, and holds its last value when none is.
    for loads in ((LOAD, 0.0), (0.0, 0.0)):
        down = on_terrain(
            1000,
            lambda i: 0.0,
            lambda i: 0.31 if i >= 800 else 0.0,
            lambda i, loads=loads: loads if i >= 800 else (LOAD, LOAD),
        )
        assert compute(down, settle_s=0.5, force_threshold_n=5.0, z_ref=Z0).fallen is True


def test_the_support_height_is_the_loaded_feet_weighted_by_load():
    def at(z_left, z_right, loads):
        return Sample(
            0.0, (0.0, 0.0, Z0), (1.0, 0.0, 0.0, 0.0), ((0, 0, z_left), (0, 0, z_right)), loads
        )

    assert support_height(at(0.001, 0.001, (37.0, 291.0)), 5.0) == 0.001  # exactly
    assert support_height(at(0.0, 0.02, (100.0, 300.0)), 5.0) == pytest.approx(0.015)
    assert support_height(at(0.0, 0.02, (100.0, 4.0)), 5.0) == 0.0
    assert support_height(at(0.0, 0.02, (0.0, 4.0)), 5.0) is None
    rows = [
        at(0.0, 0.02, (0.0, 0.0)),
        at(0.01, 0.01, (100.0, 100.0)),
        at(0.0, 0.03, (0.0, 0.0)),
        at(0.03, 0.03, (100.0, 100.0)),
    ]
    assert support_reference(rows, 5.0) == 0.01
    assert support_rise(rows, 5.0) == pytest.approx([0.0, 0.0, 0.0, 0.02])
    assert support_rise(rows, 5.0, support_ref=0.0) == pytest.approx([0.0, 0.01, 0.01, 0.03])
    assert support_reference(rows[:1], 5.0) is None
    assert support_rise(rows[:1], 5.0) == [0.0]


def test_a_non_finite_base_sample_is_an_error_not_a_still_robot():
    rows = standing(1000)
    rows[700] = Sample(
        rows[700].t, rows[700].pos, (math.nan,) * 4, rows[700].feet, rows[700].loads
    )
    with pytest.raises(ValueError, match="non-finite"):
        compute(rows, settle_s=0.5, force_threshold_n=5.0)
    rows = standing(1000)
    rows[300] = Sample(
        rows[300].t, (0.0, 0.0, math.inf), rows[300].quat, rows[300].feet, rows[300].loads
    )
    with pytest.raises(ValueError, match="non-finite"):
        compute(rows, settle_s=0.5, force_threshold_n=5.0)


def test_a_foot_at_or_under_the_threshold_counts_the_sample():
    rows = standing(1000)
    for i in (600, 601, 602):
        s = rows[i]
        rows[i] = Sample(s.t, s.pos, s.quat, s.feet, (LOAD, 5.0))  # exactly the threshold
    m = compute(rows, settle_s=0.5, force_threshold_n=5.0)
    assert m.steps_without_all_feet == 3
    # Under the window it is not counted.
    rows2 = standing(1000)
    rows2[10] = Sample(rows2[10].t, rows2[10].pos, rows2[10].quat, rows2[10].feet, (0.0, 0.0))
    assert compute(rows2, settle_s=0.5, force_threshold_n=5.0).steps_without_all_feet == 0


def test_sample_spacing_reports_the_period_and_the_longest_gap():
    rows = standing(1000)
    m = compute(rows, settle_s=0.5, force_threshold_n=5.0)
    assert m.sample_dt_median_s == pytest.approx(DT, abs=1e-12)
    assert m.sample_gap_max_s == pytest.approx(DT, abs=1e-12)
    # Five samples lost on the way: the period is unchanged, the gap says so.
    del rows[700:705]
    m = compute(rows, settle_s=0.5, force_threshold_n=5.0)
    assert m.sample_dt_median_s == pytest.approx(DT, abs=1e-12)
    assert m.sample_gap_max_s == pytest.approx(6 * DT, abs=1e-12)
    # A one-sample window has no spacing to report.
    one = compute(standing(2), settle_s=DT, force_threshold_n=5.0)
    assert (one.sample_dt_median_s, one.sample_gap_max_s) == (0.0, 0.0)


def test_an_empty_window_is_an_error_not_a_pass():
    with pytest.raises(ValueError, match="settle"):
        compute(standing(100), settle_s=1.0, force_threshold_n=5.0)
    with pytest.raises(ValueError, match="no samples"):
        compute([], settle_s=1.0, force_threshold_n=5.0)


def test_csv_round_trip(tmp_path):
    rows = standing(7)
    path = tmp_path / "stance.csv"
    write_csv(path, rows, 2)
    header = path.read_text().splitlines()[0].split(",")
    assert header == columns(2)
    assert header[-4:] == ["foot1_x", "foot1_y", "foot1_z", "foot1_load"]
    back = read_csv(path)
    assert back == rows
    assert from_row(dict(zip(columns(2), map(str, to_row(rows[3])), strict=True))) == rows[3]


def test_the_sim_t_column_comes_last_and_the_reader_ignores_it(tmp_path):
    rows = standing(5)
    sim_t = [math.nan, 10.0, 10.002, 10.004, 10.006]
    path = tmp_path / "stance.csv"
    write_csv(path, rows, 2, sim_t)
    header = path.read_text().splitlines()[0].split(",")
    assert header == [*columns(2), "sim_t"]
    assert read_csv(path) == rows  # by name: the fixed columns are where they were
    got = read_sim_t(path)
    assert math.isnan(got[0]) and got[1:] == sim_t[1:]
    # a recording without it is byte-for-byte the old one
    plain = tmp_path / "plain.csv"
    write_csv(plain, rows, 2)
    assert plain.read_text().splitlines()[0].split(",") == columns(2)
    assert read_sim_t(plain) is None
    with pytest.raises(ValueError, match="one value per sample"):
        write_csv(path, rows, 2, sim_t[:2])
