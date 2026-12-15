"""Starts every software node (perception, localization, control).

Simulation or hardware drivers are started separately; sim.launch.py and
hardware.launch.py will include this file.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

# config/ (SSOT) is installed into amr_bringup's share folder by setup.py
CONFIG_DIR = os.path.join(get_package_share_directory('amr_bringup'), 'config')


def node(pkg, exe, params=None):
    return Node(package=pkg, executable=exe, name=exe, output='screen',
                parameters=params or [])


def generate_launch_description():
    cfg = [{'config_dir': CONFIG_DIR}]
    return LaunchDescription([
        node('amr_perception', 'lane_detection_node',
             [os.path.join(CONFIG_DIR, 'lane_detection.yaml')]),
        node('amr_perception', 'obstacle_detection_node'),
        node('amr_localization', 'localization_node',
             [os.path.join(CONFIG_DIR, 'localization.yaml'), {'config_dir': CONFIG_DIR}]),
        node('amr_control', 'mission_fsm_node', cfg),
        node('amr_control', 'motion_controller_node', cfg),
    ])
