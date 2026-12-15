"""Launch one local Livox driver for the selected robot's sensor directory."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def driver(context):
    directory = Path(LaunchConfiguration('sensor_dir').perform(context))
    override = LaunchConfiguration('mid360_config').perform(context)
    config = Path(override).expanduser() if override else directory / 'MID360_config.json'
    if not config.is_file():
        raise FileNotFoundError(f'Missing Livox network configuration: {config}')
    lidar = yaml.safe_load((directory / 'livox.yaml').read_text())['lidar']
    if lidar['cloud_format'] != 'livox_custom' or lidar['point_time_unit'] != 'ns':
        raise ValueError('Livox CustomMsg requires nanosecond offsets')
    calibration = Path(LaunchConfiguration('lidar_extrinsics_file').perform(context)).expanduser()
    if not calibration.is_file():
        raise FileNotFoundError(f'Missing lidar extrinsics: {calibration}')
    data = yaml.safe_load(calibration.read_text())
    frame = data.get('lidar_cloud_frame') if isinstance(data, dict) else None
    if not isinstance(frame, str) or not frame.strip():
        raise ValueError(f'{calibration}: missing lidar_cloud_frame')
    return [Node(
        package='livox_ros_driver2', executable='livox_ros_driver2_node',
        parameters=[{'xfer_format': 1, 'multi_topic': 0, 'data_src': 0,
                     'publish_freq': float(lidar['scan_rate']), 'output_data_type': 0,
                     'frame_id': frame.strip(), 'user_config_path': str(config.absolute()),
                     'cmdline_input_bd_code': 'livox0000000001'}],
        remappings=[('livox/lidar', lidar['cloud_topic']), ('livox/imu', lidar['imu_topic'])],
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('sensor_dir'),
        DeclareLaunchArgument('lidar_extrinsics_file'),
        DeclareLaunchArgument('mid360_config', default_value=''),
        OpaqueFunction(function=driver),
    ])
