"""One-command full simulation bringup: Gazebo world + robot + perception + localization + control."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    sim_share = get_package_share_directory('amr_simulation')
    bringup_share = get_package_share_directory('amr_bringup')

    world_arg = DeclareLaunchArgument(
        'world',
        default_value='two_lane',
        description='World to load: straight_lane (Task 1) or two_lane (Task 2)',
    )
    gui_arg = DeclareLaunchArgument(
        'gui',
        default_value='true',
        description='Start Gazebo GUI client',
    )
    y_arg = DeclareLaunchArgument(
        'y',
        default_value='0.0',
        description='Initial lateral spawn offset (m) for disturbance/recovery tests',
    )
    yaw_arg = DeclareLaunchArgument(
        'yaw',
        default_value='0.0',
        description='Initial yaw spawn offset (rad) for heading recovery tests',
    )
    randomize_arg = DeclareLaunchArgument(
        'randomize',
        default_value='false',
        description='Randomize initial spawn y and yaw on every launch',
    )
    y_range_arg = DeclareLaunchArgument(
        'y_range',
        default_value='0.035',
        description='Max random lateral offset (m) when randomize:=true',
    )
    yaw_range_arg = DeclareLaunchArgument(
        'yaw_range',
        default_value='0.06',
        description='Max random yaw offset (rad) when randomize:=true',
    )
    seed_arg = DeclareLaunchArgument(
        'seed',
        default_value='',
        description='Optional integer seed for reproducible randomized runs',
    )

    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(sim_share, 'launch', 'sim.launch.py')
        ),
        launch_arguments={
            'world': LaunchConfiguration('world'),
            'gui': LaunchConfiguration('gui'),
            'y': LaunchConfiguration('y'),
            'yaw': LaunchConfiguration('yaw'),
            'randomize': LaunchConfiguration('randomize'),
            'y_range': LaunchConfiguration('y_range'),
            'yaw_range': LaunchConfiguration('yaw_range'),
            'seed': LaunchConfiguration('seed'),
        }.items(),
    )

    core_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_share, 'launch', 'core.launch.py')
        ),
    )

    return LaunchDescription([
        world_arg,
        gui_arg,
        y_arg,
        yaw_arg,
        randomize_arg,
        y_range_arg,
        yaw_range_arg,
        seed_arg,
        sim_launch,
        core_launch,
    ])
