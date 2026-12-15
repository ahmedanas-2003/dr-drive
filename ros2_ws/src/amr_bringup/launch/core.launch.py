"""Starts every software node (perception, localization, control).

Simulation or hardware drivers are started separately; sim.launch.py and
hardware.launch.py will include this file.
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _default_config_dir() -> str:
    current = os.path.dirname(os.path.realpath(__file__))
    for _ in range(8):
        candidate = os.path.join(current, 'config')
        if os.path.isfile(os.path.join(candidate, 'lane_detection.yaml')):
            return candidate
        parent = os.path.dirname(current)
        if parent == current:
            break
        current = parent
    return ''


def _node(pkg: str, exe: str, params_file: str = '') -> Node:
    kwargs = {'package': pkg, 'executable': exe, 'name': exe, 'output': 'screen'}
    if params_file:
        kwargs['parameters'] = [params_file]
    return Node(**kwargs)


def _launch_setup(context, *_args, **_kwargs):
    config_dir = LaunchConfiguration('config_dir').perform(context)
    return [
        _node('amr_perception', 'lane_detection_node', os.path.join(config_dir, 'lane_detection.yaml')),
        _node('amr_perception', 'obstacle_detection_node', os.path.join(config_dir, 'obstacle_detection.yaml')),
        _node('amr_localization', 'localization_node', os.path.join(config_dir, 'localization.yaml')),
        _node('amr_control', 'mission_fsm_node'),
        _node('amr_control', 'motion_controller_node'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'config_dir',
            default_value=_default_config_dir(),
            description='Path to repository SSOT config/ directory',
        ),
        OpaqueFunction(function=_launch_setup),
    ])
