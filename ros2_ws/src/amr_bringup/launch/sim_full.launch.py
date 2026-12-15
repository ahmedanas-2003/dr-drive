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

    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(sim_share, 'launch', 'sim.launch.py')
        ),
        launch_arguments={
            'world': LaunchConfiguration('world'),
            'gui': LaunchConfiguration('gui'),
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
        sim_launch,
        core_launch,
    ])
