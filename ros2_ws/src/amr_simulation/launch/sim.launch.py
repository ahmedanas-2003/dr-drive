"""Launch Gazebo Classic 11 with Task 1 (straight_lane) or Task 2 (two_lane) world."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context, *_args, **_kwargs):
    world_name = LaunchConfiguration('world').perform(context)
    gui = LaunchConfiguration('gui').perform(context)
    spawn_robot = LaunchConfiguration('spawn_robot')
    x = LaunchConfiguration('x')
    y = LaunchConfiguration('y')
    z = LaunchConfiguration('z')
    yaw = LaunchConfiguration('yaw')

    sim_share = get_package_share_directory('amr_simulation')
    world_path = os.path.join(sim_share, 'worlds', f'{world_name}.world')
    if not os.path.isfile(world_path):
        raise FileNotFoundError(
            f"Unknown world '{world_name}': expected '{world_path}' "
            "(valid options: straight_lane, two_lane)"
        )

    gazebo_share = get_package_share_directory('gazebo_ros')
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_share, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={'world': world_path, 'gui': gui}.items(),
    )

    desc_share = get_package_share_directory('amr_description')
    install_share_dir = os.path.dirname(desc_share)
    existing_model_path = os.environ.get('GAZEBO_MODEL_PATH', '')
    model_path = (
        f'{install_share_dir}:{existing_model_path}'
        if existing_model_path
        else install_share_dir
    )

    actions = [
        SetEnvironmentVariable(name='GAZEBO_MODEL_PATH', value=model_path),
        gazebo,
    ]

    urdf_path = os.path.join(desc_share, 'urdf', 'dr-drive.urdf')
    if os.path.isfile(urdf_path):
        with open(urdf_path, 'r', encoding='utf-8') as f:
            robot_description = f.read()

        rsp = Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
            condition=IfCondition(spawn_robot),
        )
        spawner = Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            output='screen',
            arguments=[
                '-topic', 'robot_description',
                '-entity', 'dr_drive',
                '-x', x,
                '-y', y,
                '-z', z,
                '-Y', yaw,
            ],
            condition=IfCondition(spawn_robot),
        )
        actions.extend([rsp, spawner])

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'world',
            default_value='two_lane',
            description='World to load: straight_lane (Task 1) or two_lane (Task 2)',
        ),
        DeclareLaunchArgument(
            'gui',
            default_value='true',
            description='Start Gazebo GUI client',
        ),
        DeclareLaunchArgument(
            'spawn_robot',
            default_value='true',
            description='Spawn dr-drive URDF from amr_description',
        ),
        DeclareLaunchArgument('x', default_value='0.0', description='Robot spawn X (m)'),
        DeclareLaunchArgument('y', default_value='0.0', description='Robot spawn Y (m)'),
        DeclareLaunchArgument('z', default_value='0.08', description='Robot spawn Z (m)'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='Robot spawn yaw (rad)'),
        OpaqueFunction(function=_launch_setup),
    ])
