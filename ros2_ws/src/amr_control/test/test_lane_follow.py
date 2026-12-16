"""Tests for lane_follow_command (safety rules) and config_loader (reads config/)."""

import os
import pytest
from amr_control.control_law import lane_follow_command
from amr_control.config_loader import load_control_params

P = dict(k_heading=1.0, k_cross_track=1.0, k_soft=0.5, v_target=0.35,
         v_max=0.60, omega_max=2.0, confidence_min=0.5, lane_timeout=0.5)


def test_fresh_confident_lane_drives_forward():
    v, w = lane_follow_command(0.0, 0.0, 0.9, 0.05, P)
    assert v == P['v_target'] and w == 0.0


def test_no_lane_yet_stops():
    assert lane_follow_command(0.0, 0.0, 0.9, None, P) == (0.0, 0.0)


def test_old_lane_message_stops():
    assert lane_follow_command(0.0, 0.0, 0.9, 1.0, P) == (0.0, 0.0)


def test_low_confidence_stops():
    assert lane_follow_command(0.05, 0.0, 0.2, 0.05, P) == (0.0, 0.0)


def test_turn_is_clamped():
    _, w = lane_follow_command(0.0, 10.0, 0.9, 0.05, P)
    assert w == P['omega_max']


CONFIG = os.path.expanduser('~/dr-drive/config')


@pytest.mark.skipif(not os.path.isdir(CONFIG), reason='repo config/ not found')
def test_loader_reads_team_config():
    p = load_control_params(CONFIG)
    for key in P:
        assert key in p
    assert p['v_target'] <= p['v_max'] and p['lane_width'] == 0.40


@pytest.mark.skipif(not os.path.isdir(CONFIG), reason='repo config/ not found')
def test_perception_signs_are_converted():
    """amr_perception: lateral_offset > 0 = lane centre RIGHT of robot -> robot must turn right."""
    from amr_control.controller import MotionController
    from amr_control import mission_states as ms
    p = load_control_params(CONFIG)
    ctl = MotionController(p, 0.05)
    _, w_offset = ctl.step(ms.LANE_FOLLOW_RIGHT, (+0.05, 0.0, 1.0), 0.05, None, None, None)
    _, w_heading = ctl.step(ms.LANE_FOLLOW_RIGHT, (0.0, +0.1, 1.0), 0.05, None, None, None)
    assert w_offset < 0 and w_heading < 0
