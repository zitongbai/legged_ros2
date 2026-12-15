"""Display a model without starting a hardware interface."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    gui = LaunchConfiguration('gui')
    model = PathJoinSubstitution([FindPackageShare(LaunchConfiguration('description_package')),
                                  'urdf', LaunchConfiguration('description_file')])
    description = ParameterValue(Command([
        'xacro ', model, ' prefix:=', LaunchConfiguration('prefix')]), value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument('description_package'),
        DeclareLaunchArgument('description_file'),
        DeclareLaunchArgument('rviz_config'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('prefix', default_value='""'),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             condition=IfCondition(gui)),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description}]),
        Node(package='rviz2', executable='rviz2', arguments=['-d', LaunchConfiguration('rviz_config')],
             condition=IfCondition(gui)),
    ])
