"""Unit tests for UltrasonicObstacleFilter in amr_perception.obstacle_detection_node."""

import pytest

from amr_perception.obstacle_detection_node import UltrasonicObstacleFilter


def _make_filter():
    return UltrasonicObstacleFilter(
        min_valid_range_m=0.05,
        detect_distance_m=1.20,
        filter_window=5,
        confirm_hits=3,
        clear_misses=3,
    )


def test_single_spike_does_not_trigger():
    f = _make_filter()
    assert f.update(2.5, 0.02, 4.0) is None
    assert f.update(0.6, 0.02, 4.0) is None  # single spike
    assert f.update(2.5, 0.02, 4.0) is None
    assert f.update(2.6, 0.02, 4.0) is None


def test_confirm_after_consecutive_hits_and_clear_after_misses():
    f = _make_filter()
    assert f.update(0.90, 0.02, 4.0) is None   # hit 1
    assert f.update(0.85, 0.02, 4.0) is None   # hit 2
    dist = f.update(0.80, 0.02, 4.0)           # hit 3 -> confirmed!
    assert dist == pytest.approx(0.85, abs=1e-6)

    # Single miss (+inf) keeps obstacle active (debounce)
    assert f.update(float('inf'), 0.02, 4.0) is not None  # miss 1
    assert f.update(float('inf'), 0.02, 4.0) is not None  # miss 2
    assert f.update(float('inf'), 0.02, 4.0) is None      # miss 3 -> cleared!


def test_invalid_nan_and_too_close_readings_ignored():
    f = _make_filter()
    assert f.update(float('nan'), 0.02, 4.0) is None
    assert f.update(0.01, 0.02, 4.0) is None  # below min_valid_range_m (0.05)
    assert f.update(0.03, 0.02, 4.0) is None  # below min_valid_range_m (0.05)
    assert f.update(float('-inf'), 0.02, 4.0) is None
