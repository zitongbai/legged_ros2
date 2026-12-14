"""Delegate a standalone local lidar launch to the robot's sensor entry point."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    robot = LaunchConfiguration('robot')
    source = PythonLaunchDescriptionSource(PathJoinSubstitution([
        FindPackageShare([robot, '_description']), 'launch', 'sensors.launch.py']))
    return LaunchDescription([
        DeclareLaunchArgument('robot', description='Robot description package prefix'),
        IncludeLaunchDescription(source, launch_arguments={'lidar_only': 'true'}.items()),
    ])
