"""Tests for the lane-change path and command (C6) and the speed PI (C5)."""

import math
from amr_control.control_law import (quintic_shift, lane_change_reference,
                                     lane_change_command, SpeedPI)

P = dict(k_heading=1.0, k_cross_track=1.0, k_soft=0.5, v_target=0.35, v_max=0.60,
         omega_max=2.0, max_yaw_rate=1.0, change_length=1.0, pose_timeout=0.5)


def test_quintic_starts_and_ends_flat():
    assert quintic_shift(0.0) == (0.0, 0.0, 0.0)
    s, ds, dds = quintic_shift(1.0)
    assert math.isclose(s, 1.0) and abs(ds) < 1e-9 and abs(dds) < 1e-9


def test_path_goes_from_start_to_one_lane_over():
    y_start, _, _ = lane_change_reference(2.0, 2.0, 0.0, 0.40, 1.0)
    y_end, h_end, _ = lane_change_reference(3.0, 2.0, 0.0, 0.40, 1.0)
    y_after, _, _ = lane_change_reference(4.0, 2.0, 0.0, 0.40, 1.0)
    assert y_start == 0.0 and math.isclose(y_end, 0.40) and math.isclose(y_after, 0.40)
    assert abs(h_end) < 1e-9


def test_left_change_turns_left_right_change_turns_right():
    _, w_left = lane_change_command((2.2, 0.0, 0.0), (2.0, 0.0, +0.40), 0.0, P)
    _, w_right = lane_change_command((2.2, 0.40, 0.0), (2.0, 0.40, -0.40), 0.0, P)
    assert w_left > 0 and w_right < 0


def test_lane_change_turn_respects_max_yaw_rate():
    _, w = lane_change_command((2.2, -0.5, -1.0), (2.0, 0.0, +0.40), 0.0, P)
    assert abs(w) <= P['max_yaw_rate']


def test_lane_change_stops_without_fresh_pose():
    assert lane_change_command(None, (2.0, 0.0, 0.4), None, P) == (0.0, 0.0)
    assert lane_change_command((2.2, 0.0, 0.0), (2.0, 0.0, 0.4), 1.0, P) == (0.0, 0.0)


def test_entry_yaw_aligned_lane_change_ignores_odom_heading_offset():
    """A 4-tuple plan rotated by yaw0 gives identical omega to an unrotated plan."""
    yaw0 = 0.08  # ~4.6 deg initial odom-vs-world misalignment
    c0, s0 = math.cos(yaw0), math.sin(yaw0)
    # 0.30 m forward along entry heading, 0.05 m left of entry heading
    dx, dy = 0.30 * c0 - 0.05 * s0, 0.30 * s0 + 0.05 * c0
    _, w_unrotated = lane_change_command((2.30, 0.05, 0.02), (2.0, 0.0, 0.40, 0.0), 0.0, P)
    _, w_rotated = lane_change_command((2.0 + dx, dy, yaw0 + 0.02), (2.0, 0.0, 0.40, yaw0), 0.0, P)
    assert math.isclose(w_rotated, w_unrotated, abs_tol=1e-9)


def test_speed_pi_passes_through_without_measurement():
    pi = SpeedPI(1.0, 0.1, 0.60)
    assert pi.update(0.35, None, 0.05) == 0.35


def test_speed_pi_pushes_harder_when_too_slow():
    pi = SpeedPI(1.0, 0.1, 0.60)
    assert pi.update(0.35, 0.28, 0.05) > 0.35


def test_speed_pi_removes_steady_error():
    """A robot that only reaches 80% of the command still ends at the target speed."""
    pi = SpeedPI(1.0, 0.5, 0.60)
    v = 0.0
    for _ in range(2000):
        cmd = pi.update(0.35, v, 0.05)
        v += (0.8 * cmd - v) * 0.3            # simple slow robot
    assert abs(v - 0.35) < 0.005


def test_speed_pi_never_exceeds_limits_and_does_not_wind_up():
    pi = SpeedPI(1.0, 0.1, 0.60)
    for _ in range(500):
        assert 0.0 <= pi.update(0.35, 0.0, 0.05) <= 0.60     # stuck robot: saturates
    assert pi.integral < 10.0                                  # integral did not run away


def test_speed_pi_smooth_with_fast_or_slow_motors():
    """Config gains (kp 0.3, ki 0.8): no zig-zag, reaches target, 20% loss removed."""
    for tau in (0.05, 0.15, 0.3):
        for gain in (1.0, 0.8):
            pi = SpeedPI(0.3, 0.8, 0.60)
            v, cmds = 0.0, []
            for _ in range(300):
                cmd = pi.update(0.35, v, 0.05)
                v += (gain * cmd - v) * min(1.0, 0.05 / tau)
                cmds.append(cmd)
            assert abs(v - 0.35) < 0.005
            assert max(abs(cmds[i] - cmds[i - 1]) for i in range(150, 300)) < 1e-3
