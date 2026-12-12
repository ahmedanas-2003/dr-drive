"""TEST: control nodes + fake world (no Gazebo, no perception, no localization).

  ros2 launch amr_bringup fake_world.launch.py task:=2
  ros2 launch amr_bringup fake_world.launch.py task:=1 lane_delay:=0.2
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

CONFIG_DIR = os.path.join(get_package_share_directory('amr_bringup'), 'config')


def generate_launch_description():
    cfg = [{'config_dir': CONFIG_DIR}]
    world_params = [{
        'task': ParameterValue(LaunchConfiguration('task'), value_type=int),
        'lane_delay': ParameterValue(LaunchConfiguration('lane_delay'), value_type=float),
    }]
    return LaunchDescription([
        DeclareLaunchArgument('task', default_value='2'),
        DeclareLaunchArgument('lane_delay', default_value='0.1'),
        Node(package='amr_control', executable='fake_world_node', name='fake_world_node',
             output='screen', parameters=world_params),
        Node(package='amr_control', executable='mission_fsm_node', name='mission_fsm_node',
             output='screen', parameters=cfg),
        Node(package='amr_control', executable='motion_controller_node',
             name='motion_controller_node', output='screen', parameters=cfg),
    ])
