"""Unit tests for the control law: each test is one expected behaviour."""

import math
from amr_control.control_law import stanley_omega, limit_cmd

GAINS = dict(k_heading=1.0, k_cross_track=1.0, k_soft=0.5)   # config/control_gains.yaml
V = 0.35                                                    # v_target


def test_on_centre_and_aligned_goes_straight():
    assert stanley_omega(0.0, 0.0, V, **GAINS) == 0.0


def test_right_of_centre_turns_left():
    assert stanley_omega(+0.05, 0.0, V, **GAINS) > 0.0


def test_left_of_centre_turns_right():
    assert stanley_omega(-0.05, 0.0, V, **GAINS) < 0.0


def test_lane_to_the_left_of_nose_turns_left():
    assert stanley_omega(0.0, +0.1, V, **GAINS) > 0.0


def test_symmetric():
    left = stanley_omega(-0.05, -0.1, V, **GAINS)
    right = stanley_omega(+0.05, +0.1, V, **GAINS)
    assert math.isclose(left, -right)


def test_offset_correction_is_bounded():
    huge = stanley_omega(100.0, 0.0, V, **GAINS)
    assert huge <= GAINS['k_heading'] * math.pi / 2 + 1e-9


def test_gentler_at_higher_speed():
    slow = stanley_omega(0.05, 0.0, 0.1, **GAINS)
    fast = stanley_omega(0.05, 0.0, 0.6, **GAINS)
    assert fast < slow


def test_works_at_zero_speed():
    assert math.isfinite(stanley_omega(0.05, 0.0, 0.0, **GAINS))


def test_limits_clamp_speed_and_turn():
    v, w = limit_cmd(1.0, 5.0, v_max=0.60, omega_max=2.0)
    assert (v, w) == (0.60, 2.0)


def test_limits_never_reverse():
    v, _ = limit_cmd(-0.3, 0.0, v_max=0.60, omega_max=2.0)
    assert v == 0.0
