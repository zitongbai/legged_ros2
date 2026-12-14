"""Bridge the torso IMU and optionally start a local driver instead of the onboard lidar."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def sensors(context):
    directory = Path(get_package_share_directory('g1_description')) / 'config' / 'sensors'
    only = LaunchConfiguration('lidar_only').perform(context) == 'true'
    profile = LaunchConfiguration('sensors').perform(context)
    config = LaunchConfiguration('mid360_config').perform(context)
    if profile == 'unitree' and (only or config):
        raise ValueError('The onboard service is managed separately. Select livox for local use.')
    actions = []
    if not only:
        imu = yaml.safe_load((directory / f'{profile}.yaml').read_text())['robot_imu']
        actions.append(Node(package='legged_unitree_hardware', executable='g1_secondary_imu_node',
                            remappings=[('/imu_in_torso/data', imu['topic'])]))
    if profile == 'livox':
        launch = Path(get_package_share_directory('legged_description')) / 'launch'
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(launch / 'livox.launch.py')),
            launch_arguments={'sensor_dir': str(directory), 'mid360_config': config}.items()))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('sensors', default_value='livox', choices=['livox', 'unitree'],
                              description='Stop the onboard lidar_driver before using livox'),
        DeclareLaunchArgument('lidar_only', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('mid360_config', default_value=''),
        OpaqueFunction(function=sensors),
    ])
