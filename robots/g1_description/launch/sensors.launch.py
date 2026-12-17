"""Bridge the torso IMU and optionally start a local driver instead of the onboard lidar."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from legged_description.bringup import calibration_arg, defaults, include, share
import yaml


PACKAGE = 'g1_description'


def sensors(context):
    directory = share(PACKAGE) / 'config/sensors'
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
        actions.append(include('legged_description', 'livox', sensor_dir=str(directory),
                               lidar_extrinsics_file=LaunchConfiguration('lidar_extrinsics_file'),
                               mid360_config=config))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('sensors', default_value=defaults(PACKAGE)['sensors'],
                              choices=['livox', 'unitree'],
                              description='Stop the onboard lidar_driver before using livox'),
        DeclareLaunchArgument('lidar_only', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('mid360_config', default_value=''),
        calibration_arg(PACKAGE),
        OpaqueFunction(function=sensors),
    ])
