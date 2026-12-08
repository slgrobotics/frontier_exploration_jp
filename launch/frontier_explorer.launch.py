# Copyright 2026 Sergei Grichine
# SPDX-License-Identifier: Apache-2.0

"""Launch the Python frontier explorer with an optional robot profile."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _launch_explorer(context):
    path = Path(LaunchConfiguration('params_file').perform(context)).absolute()
    if not path.is_file():
        raise RuntimeError(f'Frontier explorer parameter file is not a file: {path}')

    overrides = {
        'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
    }
    for key in ('autostart', 'dry_run'):
        value = LaunchConfiguration(key).perform(context)
        if value:
            overrides[key] = value == 'true'
    return [
        LogInfo(msg=f'Frontier explorer parameter file: {path}'),
        Node(
            package='frontier_exploration_jp',
            executable='frontier_explorer',
            namespace=LaunchConfiguration('namespace'),
            parameters=[path, overrides],
            arguments=['--ros-args', '--log-level', LaunchConfiguration('log_level')],
            output='screen',
        ),
    ]


def generate_launch_description():
    """Declare the launch interface and resolve the parameter file at startup."""
    default = Path(get_package_share_directory('frontier_exploration_jp')) / 'config/params.yaml'
    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file', default_value=str(default), description='Frontier explorer YAML'),
        DeclareLaunchArgument('namespace', default_value='', description='Robot namespace'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false', choices=('true', 'false')),
        DeclareLaunchArgument(
            'autostart', default_value='', choices=('', 'true', 'false'),
            description='Override autostart. Leave empty to use the YAML.'),
        DeclareLaunchArgument(
            'dry_run', default_value='', choices=('', 'true', 'false'),
            description='Override dry_run. Leave empty to use the YAML.'),
        DeclareLaunchArgument('log_level', default_value='info'),
        OpaqueFunction(function=_launch_explorer),
    ])
