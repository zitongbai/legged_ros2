"""Start the external Livox driver. The robot IMU comes from the IMU broadcaster."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    directory = PathJoinSubstitution([FindPackageShare('go2_description'), 'config', 'sensors'])
    driver = PythonLaunchDescriptionSource(PathJoinSubstitution([
        FindPackageShare('legged_description'), 'launch', 'livox.launch.py']))
    return LaunchDescription([
        DeclareLaunchArgument('sensors', default_value='livox', choices=['livox']),
        DeclareLaunchArgument('mid360_config', default_value=''),
        IncludeLaunchDescription(
            driver,
            launch_arguments={'sensor_dir': directory,
                              'mid360_config': LaunchConfiguration('mid360_config')}.items()),
    ])
