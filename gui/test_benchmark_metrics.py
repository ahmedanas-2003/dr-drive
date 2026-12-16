"""Unit tests for the AMR-LNS desktop benchmark metrics tracker."""

import math
import os
import sys

import pytest

GUI_DIR = os.path.dirname(os.path.realpath(__file__))
if GUI_DIR not in sys.path:
    sys.path.insert(0, GUI_DIR)

from benchmark_metrics import (  # noqa: E402
    FINISHED,
    IDLE,
    LANE_CHANGE_LEFT,
    LANE_FOLLOW_LEFT,
    LANE_FOLLOW_RIGHT,
    BenchmarkMetrics,
    load_ssot_config,
)


def test_ssot_config_loads():
    cfg = load_ssot_config()
    assert cfg['lane_width'] == pytest.approx(0.40)
    assert cfg['track_length'] == pytest.approx(10.0)
    assert cfg['max_lane_offset'] == pytest.approx(0.07)


def test_timer_and_peak_records():
    metrics = BenchmarkMetrics(load_ssot_config())
    metrics.reset('task1')
    metrics.update_mission_state(IDLE)

    # Stationary: timer does not start
    metrics.update_state_estimate(5.0, 0.0, 0.0, 0.0, 0.0)
    assert metrics.snapshot()['time_s'] == 0.0

    # Start moving at t=6.00 s
    metrics.update_mission_state(LANE_FOLLOW_RIGHT)
    metrics.update_state_estimate(6.00, 0.0, 0.0, 0.0, 0.5)
    metrics.update_lane(lateral_offset_m=0.042, heading_error_rad=math.radians(6.5), confidence=0.9)
    metrics.update_state_estimate(11.25, 5.0, 0.03, math.radians(4.0), 1.0)
    metrics.update_lane(lateral_offset_m=-0.015, heading_error_rad=math.radians(-2.0), confidence=0.9)

    snap = metrics.snapshot()
    assert snap['time_s'] == pytest.approx(5.25, abs=1e-3)
    assert snap['max_lateral_offset_cm'] == pytest.approx(4.2, abs=1e-2)
    assert snap['max_angle_dev_deg'] == pytest.approx(6.5, abs=1e-2)
    assert snap['line_touched'] is False

    # Reach 10.0 m at t=16.37 s (10.37 s elapsed) -> locks timer
    metrics.update_state_estimate(16.37, 10.0, 0.01, 0.0, 1.0)
    metrics.update_mission_state(FINISHED)
    metrics.update_state_estimate(20.00, 10.5, 0.01, 0.0, 0.0)

    snap = metrics.snapshot()
    assert snap['completed'] is True
    assert snap['time_s'] == pytest.approx(10.37, abs=1e-3)
    assert f"{snap['time_s']:05.2f} s" == '10.37 s'


def test_line_touch_flag_following_and_lane_change():
    metrics = BenchmarkMetrics(load_ssot_config())
    metrics.reset('task2')
    metrics.update_mission_state(LANE_FOLLOW_RIGHT)
    metrics.update_state_estimate(0.0, 0.0, 0.0, 0.0, 0.5)

    # Stay inside right lane -> clean
    metrics.update_state_estimate(1.0, 1.0, 0.04, 0.0, 0.5)
    assert metrics.snapshot()['line_touched'] is False
    assert metrics.snapshot()['line_touches'] == 0

    # Cross middle tape legally during LANE_CHANGE_LEFT -> still clean
    metrics.update_mission_state(LANE_CHANGE_LEFT)
    metrics.update_state_estimate(2.0, 2.0, 0.20, 0.1, 0.5)
    assert metrics.snapshot()['line_touched'] is False

    # Touch left lane inner tape during LANE_FOLLOW_LEFT (center=0.40, y=0.50 -> 10 cm > 7 cm)
    metrics.update_mission_state(LANE_FOLLOW_LEFT)
    metrics.update_state_estimate(3.0, 3.0, 0.50, 0.0, 0.5)
    metrics.update_state_estimate(3.2, 3.2, 0.51, 0.0, 0.5)  # same touch event
    metrics.update_state_estimate(3.5, 3.5, 0.40, 0.0, 0.5)  # back inside lane

    snap = metrics.snapshot()
    assert snap['line_touched'] is True  # stays latched
    assert snap['line_touches'] == 1
