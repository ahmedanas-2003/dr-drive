"""Tests for the speed-dependent lane-change length and trigger distance (C7)."""

from amr_control.config_loader import lane_change_geometry, QUINTIC_PEAK_BEND

ARGS = dict(shift=0.40, length_min=1.0, max_yaw_rate=1.0, trigger_min=1.2,
            confirm_count=3, reading_period=0.1, clearance=0.3)


def test_slow_speed_keeps_the_minimum_length():
    length, trigger = lane_change_geometry(0.2, **ARGS)
    assert length == 1.0 and trigger >= 1.2


def test_faster_means_longer_change_and_earlier_trigger():
    l_slow, t_slow = lane_change_geometry(0.35, **ARGS)
    l_fast, t_fast = lane_change_geometry(0.60, **ARGS)
    assert l_fast > l_slow and t_fast > t_slow


def test_peak_turn_rate_stays_below_80_percent_of_limit():
    for v in (0.35, 0.5, 0.75):
        length, _ = lane_change_geometry(v, **ARGS)
        peak = v * 0.40 * QUINTIC_PEAK_BEND / length**2
        assert peak <= 0.8 * 1.0 + 1e-9


def test_change_finishes_before_the_box():
    for v in (0.35, 0.5, 0.75):
        length, trigger = lane_change_geometry(v, **ARGS)
        confirm_travel = v * 3 * 0.1
        assert trigger - confirm_travel - length >= 0.3 - 1e-9
