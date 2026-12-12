"""Starts the two control-side nodes, with config/ passed as config_dir."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

CONFIG_DIR = os.path.join(get_package_share_directory('amr_bringup'), 'config')


def generate_launch_description():
    cfg = [{'config_dir': CONFIG_DIR}]
    return LaunchDescription([
        Node(package='amr_control', executable='mission_fsm_node',
             name='mission_fsm_node', output='screen', parameters=cfg),
        Node(package='amr_control', executable='motion_controller_node',
             name='motion_controller_node', output='screen', parameters=cfg),
    ])
