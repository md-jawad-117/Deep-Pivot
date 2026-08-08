"""Starts Gazebo with underwater_world.sdf and the ros_gz topic bridge."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('underwater_sim')
    world = os.path.join(pkg, 'worlds', 'underwater_world.sdf')
    bridge_config = os.path.join(pkg, 'config', 'bridge.yaml')
    models = os.path.join(pkg, 'models')

    resource_path = models
    if os.environ.get('GZ_SIM_RESOURCE_PATH'):
        resource_path = models + os.pathsep + os.environ['GZ_SIM_RESOURCE_PATH']

    gz_args = LaunchConfiguration('gz_args')

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'),
            'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': [gz_args, ' ', world]}.items(),
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        parameters=[{'config_file': bridge_config,
                     'use_sim_time': True}],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'gz_args', default_value='-r -v 3',
            description='Arguments passed to gz sim, e.g. -s -r -v 3 for headless'),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', resource_path),
        gz_sim,
        bridge,
    ])
