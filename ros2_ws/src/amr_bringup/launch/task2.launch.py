"""Task 2: lane following with two obstacles and lane changes (Gazebo + full stack).

    ros2 launch amr_bringup task2.launch.py              # run the task
    ros2 launch amr_bringup task2.launch.py demo:=true   # + rqt_graph and the lane camera view
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    bringup_share = get_package_share_directory('amr_bringup')
    demo = LaunchConfiguration('demo')

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Gazebo GUI'),
        DeclareLaunchArgument('demo', default_value='false',
                              description='Also open rqt_graph and the lane debug image'),
        DeclareLaunchArgument('y', default_value='0.0',
                              description='Initial lateral spawn offset (m)'),
        DeclareLaunchArgument('yaw', default_value='0.0',
                              description='Initial heading spawn offset (rad)'),
        DeclareLaunchArgument('randomize', default_value='false',
                              description='Randomize initial spawn y and yaw on every launch'),
        DeclareLaunchArgument('y_range', default_value='0.035',
                              description='Max random lateral offset (m) when randomize:=true'),
        DeclareLaunchArgument('yaw_range', default_value='0.06',
                              description='Max random yaw offset (rad) when randomize:=true'),
        DeclareLaunchArgument('seed', default_value='',
                              description='Optional RNG seed for reproducible randomized runs'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(bringup_share, 'launch', 'sim_full.launch.py')),
            launch_arguments={
                'world': 'two_lane',
                'gui': LaunchConfiguration('gui'),
                'y': LaunchConfiguration('y'),
                'yaw': LaunchConfiguration('yaw'),
                'randomize': LaunchConfiguration('randomize'),
                'y_range': LaunchConfiguration('y_range'),
                'yaw_range': LaunchConfiguration('yaw_range'),
                'seed': LaunchConfiguration('seed'),
            }.items(),
        ),
        # Progress-day views: node/topic graph and what the camera detects
        ExecuteProcess(cmd=['rqt_graph'], condition=IfCondition(demo), output='screen'),
        ExecuteProcess(cmd=['ros2', 'run', 'rqt_image_view', 'rqt_image_view',
                            '/lane_debug_image'],
                       condition=IfCondition(demo), output='screen'),
    ])
