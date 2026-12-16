"""Benchmark metrics tracker for the AMR-LNS native PyQt5 app.

Loads all track and vehicle constants from SSOT config/ files and tracks:
  1. Completion timer (seconds to 2 decimal places, 00.00 s) until end of line
  2. Max lateral offset record (cm)
  3. Max angle deviation record (deg)
  4. Latched line-touch flag + rising-edge touch counter
"""

from __future__ import annotations

import math
import os
import threading
from typing import Any, Dict, Optional

import yaml


# Canonical Mission FSM states (HANDBOOK.md §10.2)
IDLE = 0
LANE_FOLLOW_RIGHT = 1
LANE_FOLLOW_LEFT = 2
LANE_CHANGE_LEFT = 3
LANE_CHANGE_RIGHT = 4
OBSTACLE_STOP = 5
FINISHED = 6
FAULT = 7

FOLLOWING_STATES = {LANE_FOLLOW_RIGHT, LANE_FOLLOW_LEFT}
CHANGING_STATES = {LANE_CHANGE_LEFT, LANE_CHANGE_RIGHT}


def resolve_config_dir(explicit_dir: str = '') -> str:
    """Locate the repository SSOT config/ folder."""
    if explicit_dir:
        resolved = os.path.abspath(explicit_dir)
        if not os.path.isdir(resolved):
            raise FileNotFoundError(f"Configured config_dir does not exist: '{resolved}'")
        return resolved

    current = os.path.dirname(os.path.realpath(__file__))
    for _ in range(8):
        candidate = os.path.join(current, 'config')
        if os.path.isfile(os.path.join(candidate, 'lane_geometry.yaml')):
            return candidate
        parent = os.path.dirname(current)
        if parent == current:
            break
        current = parent
    raise FileNotFoundError('Could not locate SSOT config/ directory containing lane_geometry.yaml')


def load_ssot_config(config_dir: str = '') -> Dict[str, Any]:
    """Load geometry and vehicle dimensions from SSOT config/*.yaml."""
    cfg_dir = resolve_config_dir(config_dir)
    with open(os.path.join(cfg_dir, 'lane_geometry.yaml'), 'r', encoding='utf-8') as f:
        lane_geo = yaml.safe_load(f) or {}
    with open(os.path.join(cfg_dir, 'robot_params.yaml'), 'r', encoding='utf-8') as f:
        robot_cfg = yaml.safe_load(f) or {}

    track = lane_geo.get('track', {})
    amr = robot_cfg.get('amr', {})

    lane_width = float(track['lane_width'])
    track_length = float(track['track_length'])
    track_width = float(amr['track_width'])
    tape_half = 0.01  # 2 cm electrical tape (matches Gazebo worlds & run_checker.py)
    robot_half_width = track_width / 2.0
    robot_half_length = 0.13  # matches URDF & run_checker.py

    return {
        'config_dir': cfg_dir,
        'lane_width': lane_width,
        'track_length': track_length,
        'robot_half_width': robot_half_width,
        'robot_half_length': robot_half_length,
        'tape_half': tape_half,
        'max_lane_offset': lane_width / 2.0 - tape_half - robot_half_width,
    }


class BenchmarkMetrics:
    """Thread-safe tracker for the 5 benchmark fields shown in the desktop app."""

    MOVE_SPEED_THRESHOLD = 0.02  # m/s (matches run_checker.py)
    MIN_LANE_CONFIDENCE = 0.30

    def __init__(self, config: Dict[str, Any]):
        self.cfg = config
        self._lock = threading.Lock()
        self._task = ''
        self._reset_unlocked()

    def _reset_unlocked(self) -> None:
        self._fsm_state: int = IDLE
        self._start_t: Optional[float] = None
        self._start_x: float = 0.0
        self._start_y: float = 0.0
        self._last_t: Optional[float] = None
        self._elapsed_s: float = 0.0
        self._time_to_end_s: Optional[float] = None
        self._distance_m: float = 0.0
        self._max_lateral_offset_m: float = 0.0
        self._max_angle_dev_deg: float = 0.0
        self._line_touched: bool = False
        self._line_touches: int = 0
        self._touching_now: bool = False

    def reset(self, task: Optional[str] = None) -> None:
        """Reset all records for a fresh run."""
        with self._lock:
            if task is not None:
                self._task = task
            self._reset_unlocked()

    def update_mission_state(self, state: int) -> None:
        """Update FSM state; locks timer when FINISHED is reached."""
        with self._lock:
            self._fsm_state = int(state)
            if (
                self._fsm_state == FINISHED
                and self._start_t is not None
                and self._time_to_end_s is None
                and self._last_t is not None
            ):
                self._time_to_end_s = max(0.0, self._last_t - self._start_t)
                self._elapsed_s = self._time_to_end_s

    def update_lane(self, lateral_offset_m: float, heading_error_rad: float, confidence: float) -> None:
        """Record peak lateral offset and angle deviation from /perception/lane."""
        with self._lock:
            if self._start_t is None or self._time_to_end_s is not None:
                return
            if confidence < self.MIN_LANE_CONFIDENCE:
                return
            if self._fsm_state not in FOLLOWING_STATES:
                return
            self._max_lateral_offset_m = max(self._max_lateral_offset_m, abs(lateral_offset_m))
            self._max_angle_dev_deg = max(
                self._max_angle_dev_deg, abs(math.degrees(heading_error_rad))
            )

    def update_state_estimate(
        self,
        t_sec: float,
        px: float,
        py: float,
        yaw_rad: float,
        v: float,
    ) -> None:
        """Process one /state_estimate sample for timing, peak records, and line-touch flag."""
        with self._lock:
            self._last_t = t_sec

            if self._start_t is None:
                if v > self.MOVE_SPEED_THRESHOLD:
                    self._start_t = t_sec
                    self._start_x = px
                    self._start_y = py
                else:
                    return

            x = px - self._start_x
            y = py - self._start_y
            self._distance_m = max(0.0, x)

            track_length = self.cfg['track_length']
            if self._time_to_end_s is None:
                self._elapsed_s = max(0.0, t_sec - self._start_t)
                if x >= track_length:
                    self._time_to_end_s = self._elapsed_s
            else:
                self._elapsed_s = self._time_to_end_s
                return

            lane_width = self.cfg['lane_width']
            tape_half = self.cfg['tape_half']
            max_offset = self.cfg['max_lane_offset']
            half_w = self.cfg['robot_half_width']
            half_l = self.cfg['robot_half_length']

            touching = False
            if self._fsm_state in FOLLOWING_STATES and x < track_length:
                centre = 0.0 if self._fsm_state == LANE_FOLLOW_RIGHT else lane_width
                dev = abs(y - centre)
                self._max_lateral_offset_m = max(self._max_lateral_offset_m, dev)
                self._max_angle_dev_deg = max(
                    self._max_angle_dev_deg, abs(math.degrees(yaw_rad))
                )
                touching = dev > max_offset
            elif self._fsm_state in CHANGING_STATES and x < track_length:
                half = half_w * abs(math.cos(yaw_rad)) + half_l * abs(math.sin(yaw_rad))
                left_margin = (1.5 * lane_width - tape_half) - (y + half)
                right_margin = (y - half) - (-0.5 * lane_width + tape_half)
                touching = min(left_margin, right_margin) < 0.0

            if touching and not self._touching_now:
                self._line_touches += 1
                self._line_touched = True
            self._touching_now = touching

    def snapshot(self) -> Dict[str, Any]:
        """Return a thread-safe snapshot for UI rendering."""
        with self._lock:
            display_time = (
                self._time_to_end_s if self._time_to_end_s is not None else self._elapsed_s
            )
            return {
                'task': self._task,
                'started': self._start_t is not None,
                'completed': self._time_to_end_s is not None,
                'time_s': display_time,
                'distance_m': self._distance_m,
                'track_length_m': self.cfg['track_length'],
                'max_lateral_offset_cm': self._max_lateral_offset_m * 100.0,
                'max_angle_dev_deg': self._max_angle_dev_deg,
                'line_touched': self._line_touched,
                'line_touches': self._line_touches,
                'max_allowed_offset_cm': self.cfg['max_lane_offset'] * 100.0,
            }
