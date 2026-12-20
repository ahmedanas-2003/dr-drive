"""Launch Gazebo Classic 11 with Task 1 (straight_lane) or Task 2 (two_lane) world."""

import math
import os
import random

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def resolve_spawn_pose(y_str, yaw_str, randomize_str, y_range_str, yaw_range_str, seed_str=''):
    """Compute final (y, yaw, randomized) spawn values as floats.

    When randomize is truthy, draws y uniformly in [-y_range, +y_range] and
    yaw uniformly in [-yaw_range, +yaw_range]. Uses OS entropy unless seed_str
    is provided, so every run starts from a fresh realistic pose perturbation.
    """
    randomize = str(randomize_str).strip().lower() in ('true', '1', 'yes', 'on')
    if not randomize:
        return float(y_str), float(yaw_str), False

    y_max = abs(float(y_range_str))
    yaw_max = abs(float(yaw_range_str))
    seed_clean = str(seed_str).strip()
    rng = random.Random(int(seed_clean)) if seed_clean else random.SystemRandom()
    return rng.uniform(-y_max, y_max), rng.uniform(-yaw_max, yaw_max), True


def _launch_setup(context, *_args, **_kwargs):
    world_name = LaunchConfiguration('world').perform(context)
    gui = LaunchConfiguration('gui').perform(context)
    spawn_robot = LaunchConfiguration('spawn_robot')
    x = LaunchConfiguration('x')
    z = LaunchConfiguration('z')

    y_val, yaw_val, was_randomized = resolve_spawn_pose(
        LaunchConfiguration('y').perform(context),
        LaunchConfiguration('yaw').perform(context),
        LaunchConfiguration('randomize').perform(context),
        LaunchConfiguration('y_range').perform(context),
        LaunchConfiguration('yaw_range').perform(context),
        LaunchConfiguration('seed').perform(context),
    )
    y_arg_val = f'{y_val:.4f}'
    yaw_arg_val = f'{yaw_val:.4f}'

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

    mode_label = 'RANDOMIZED' if was_randomized else 'FIXED'
    spawn_log = LogInfo(
        msg=(
            f'[amr_simulation] Spawn pose ({mode_label}): '
            f'y = {y_val:+.4f} m ({y_val * 100.0:+.2f} cm), '
            f'yaw = {yaw_val:+.4f} rad ({math.degrees(yaw_val):+.2f} deg)'
        )
    )

    actions = [
        SetEnvironmentVariable(name='GAZEBO_MODEL_PATH', value=model_path),
        spawn_log,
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
                '-y', y_arg_val,
                '-z', z,
                '-Y', yaw_arg_val,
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
        DeclareLaunchArgument(
            'randomize',
            default_value='false',
            description='Randomize initial spawn y and yaw on every launch (Domain Randomization)',
        ),
        DeclareLaunchArgument(
            'y_range',
            default_value='0.035',
            description='Max absolute random lateral offset (m) when randomize:=true (default +/-3.5 cm)',
        ),
        DeclareLaunchArgument(
            'yaw_range',
            default_value='0.06',
            description='Max absolute random heading offset (rad) when randomize:=true (default +/-3.4 deg)',
        ),
        DeclareLaunchArgument(
            'seed',
            default_value='',
            description='Optional integer RNG seed for reproducible randomized runs (empty = OS random)',
        ),
        OpaqueFunction(function=_launch_setup),
    ])
