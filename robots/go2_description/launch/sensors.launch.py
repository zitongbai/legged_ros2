"""Start the external Livox driver. The IMU broadcaster provides the robot IMU."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from legged_description.bringup import calibration_arg, defaults, include, share


def generate_launch_description():
    package = 'go2_description'
    return LaunchDescription([
        DeclareLaunchArgument('sensors', default_value=defaults(package)['sensors'],
                              choices=['livox']),
        DeclareLaunchArgument('mid360_config', default_value=''),
        calibration_arg(package),
        include('legged_description', 'livox', sensor_dir=str(share(package) / 'config/sensors'),
                lidar_extrinsics_file=LaunchConfiguration('lidar_extrinsics_file'),
                mid360_config=LaunchConfiguration('mid360_config')),
    ])
