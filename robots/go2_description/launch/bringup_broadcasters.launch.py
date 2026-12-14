"""Launch go2 in broadcasters mode."""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    source = PythonLaunchDescriptionSource(PathJoinSubstitution([
        FindPackageShare('legged_unitree_hardware'), 'launch', 'bringup.launch.py',
    ]))
    return LaunchDescription([IncludeLaunchDescription(
        source, launch_arguments={'robot': 'go2', 'mode': 'broadcasters_only'}.items(),
    )])
