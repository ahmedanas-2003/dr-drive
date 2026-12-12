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
    """Return every number the controller needs, taken from config/."""
    robot = _read(config_dir, 'robot_params.yaml')['amr']
    lanes = _read(config_dir, 'lane_geometry.yaml')
    ctrl = _read(config_dir, 'control_gains.yaml')['control']

    lat = ctrl['lateral']
    lim = ctrl['limits']
    return {
        'k_heading': lat['k_heading'],
        'k_cross_track': lat['k_cross_track'],
        'k_soft': lat['k_soft'],
        'v_target': ctrl['speed_pid']['v_target'],
        # use the stricter of the robot limit and the controller limit
        'v_max': min(robot['v_max'], lim['max_linear']),
        'omega_max': min(robot['omega_max'], lim['max_angular']),
        'confidence_min': lanes['lane_detection']['confidence_min'],
        'lane_timeout': ctrl['safety']['lane_timeout'],
        'lane_width': lanes['track']['lane_width'],
    }
