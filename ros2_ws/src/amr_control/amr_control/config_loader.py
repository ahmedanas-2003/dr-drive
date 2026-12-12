"""Read the team's config/ YAML files (the SSOT) into one flat dict for control.

The files keep the leader's own layout (config/README.md allows "an explicit loader"),
so we read them with PyYAML instead of converting them to ROS parameter files.
"""

import os
import yaml


def _read(config_dir, name):
    with open(os.path.join(config_dir, name)) as f:
        return yaml.safe_load(f)


def load_control_params(config_dir):
    """Return every number the controller and the mission FSM need, taken from config/."""
    robot = _read(config_dir, 'robot_params.yaml')['amr']
    lanes = _read(config_dir, 'lane_geometry.yaml')
    ctrl = _read(config_dir, 'control_gains.yaml')['control']

    lat = ctrl['lateral']
    spd = ctrl['speed_pid']
    lc = ctrl['lane_change']
    obs = ctrl['obstacle']
    safe = ctrl['safety']
    lim = ctrl['limits']
    return {
        # lateral (Stanley)
        'k_heading': lat['k_heading'],
        'k_cross_track': lat['k_cross_track'],
        'k_soft': lat['k_soft'],
        # longitudinal (speed PI)
        'v_target': spd['v_target'],
        'kp': spd['kp'],
        'ki': spd['ki'],
        # limits: use the stricter of the robot limit and the controller limit
        'v_max': min(robot['v_max'], lim['max_linear']),
        'omega_max': min(robot['omega_max'], lim['max_angular']),
        # lane change
        'trigger_distance': lc['trigger_distance'],
        'max_yaw_rate': lc['max_yaw_rate'],
        'settle_tolerance': lc['settle_tolerance'],
        'change_length': lc['length'],
        'settle_extra': lc['settle_extra'],
        # obstacles
        'obstacle_confirm': obs['confirm_count'],
        'obstacle_conf_min': obs['confidence_min'],
        'stop_distance': obs['stop_distance'],
        # safety
        'confidence_min': lanes['lane_detection']['confidence_min'],
        'lane_timeout': safe['lane_timeout'],
        'pose_timeout': safe['pose_timeout'],
        'lane_lost_fault': safe['lane_lost_fault'],
        # track
        'lane_width': lanes['track']['lane_width'],
        'finish_distance': lanes['track']['track_length'] + ctrl['mission']['finish_margin'],
    }
