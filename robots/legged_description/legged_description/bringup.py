"""Compose shared launches with defaults owned by each robot description."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.actions import OpaqueFunction, SetLaunchConfiguration
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter
import yaml

from .controllers import goal_argument


def share(package):
    return Path(get_package_share_directory(package))


def defaults(package):
    return yaml.safe_load((share(package) / 'config/launch.yaml').read_text())


def include(package, entry, **arguments):
    path = share(package) / 'launch' / f'{entry}.launch.py'
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(path)), launch_arguments=arguments.items())


def calibration_arg(package):
    path = share(package) / 'config/calibration/lidar_extrinsics.yaml'
    return DeclareLaunchArgument('lidar_extrinsics_file', default_value=str(path))


def bringup(package, mode):
    root = share(package)
    cfg = defaults(package)
    args = [
        calibration_arg(package),
        DeclareLaunchArgument('use_rviz', default_value='false'),
        DeclareLaunchArgument('use_rqt_cm', default_value='false'),
        DeclareLaunchArgument('rviz_config',
                              default_value=str(root / 'rviz2' / cfg['rviz_config'])),
    ]
    if mode != 'broadcasters_only':
        args.extend([
            DeclareLaunchArgument('enable_lowlevel_write', default_value='false',
                                  choices=['true', 'false']),
            DeclareLaunchArgument('enable_teleop', default_value='true'),
        ])
    if mode == 'rl':
        args.append(goal_argument())
    # Keep fixed mode, controller paths and hardware internals out of --show-args.
    hardware = include(
        'legged_unitree_hardware', 'bringup', mode=mode,
        model_file=str(root / 'urdf' / cfg['description_file']),
        controllers_dir=str(root / 'config/ros2_control'),
        teleop_file=str(root / 'config/joystick_teleop.yaml'),
        joy_bridge=cfg['joy_bridge'],
        rviz_config=LaunchConfiguration('rviz_config'),
        lidar_extrinsics_file=LaunchConfiguration('lidar_extrinsics_file'))
    args.append(OpaqueFunction(function=lambda context: [hardware]))
    return LaunchDescription([GroupAction(args)])


def view_robot(package):
    cfg = defaults(package)
    return LaunchDescription([GroupAction([
        DeclareLaunchArgument('description_package', default_value=package),
        DeclareLaunchArgument('description_file', default_value=cfg['description_file']),
        DeclareLaunchArgument('rviz_config',
                              default_value=str(share(package) / 'rviz2' / cfg['rviz_config'])),
        include('legged_description', 'view_robot',
                description_package=LaunchConfiguration('description_package'),
                description_file=LaunchConfiguration('description_file'),
                rviz_config=LaunchConfiguration('rviz_config')),
    ])])


def lidar(package):
    return LaunchDescription([include(package, 'sensors', lidar_only='true')])


def _select_profile(context, directory):
    selection = LaunchConfiguration('sensors').perform(context).strip()
    path = Path(selection).expanduser()
    if not selection:
        raise ValueError('Expected a sensor profile name or YAML path')
    if not path.suffix and len(path.parts) == 1:
        path = directory / f'{selection}.yaml'
    return [SetLaunchConfiguration('sensors_file', str(path.absolute()))]


def perception(package, entry):
    root = share(package)
    config = root / 'config/perception' / f'{entry}.yaml'
    args = [
        DeclareLaunchArgument('use_sim_time', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('single_threaded', default_value='false', choices=['true', 'false']),
        SetParameter(name='use_sim_time', value=True,
                     condition=IfCondition(LaunchConfiguration('use_sim_time'))),
        SetParameter(name='executor_threads', value=1,
                     condition=IfCondition(LaunchConfiguration('single_threaded'))),
        DeclareLaunchArgument('config_file', default_value=str(config)),
        DeclareLaunchArgument('use_rviz', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('rviz_config', default_value=str(root / 'rviz2' / f'{entry}.rviz')),
    ]
    if entry == 'localization':
        args.extend([
            DeclareLaunchArgument('sensors', default_value=defaults(package)['sensors'],
                                  description='Sensor profile name or YAML path'),
            OpaqueFunction(function=_select_profile, args=[root / 'config/sensors']),
            include('legged_mapping', 'localization',
                    config_file=LaunchConfiguration('config_file'),
                    sensors=LaunchConfiguration('sensors_file')),
        ])
    else:
        args.extend([
            DeclareLaunchArgument('publish_debug_cloud', default_value='true',
                                  condition=IfCondition(LaunchConfiguration('use_rviz')),
                                  description='On with RViz, otherwise use elevation YAML'),
            include('legged_elevation', 'elevation',
                    config_file=LaunchConfiguration('config_file')),
        ])
    args.append(Node(package='rviz2', executable='rviz2', name=f'{entry}_rviz',
                     arguments=['-d', LaunchConfiguration('rviz_config')],
                     condition=IfCondition(LaunchConfiguration('use_rviz'))))
    return LaunchDescription([GroupAction(args)])


def keyboard_teleop(package):
    config = share(package) / 'config/keyboard_teleop.yaml'
    return LaunchDescription([GroupAction([
        DeclareLaunchArgument('config_file', default_value=str(config)),
        include('legged_teleop', 'keyboard_teleop',
                config_file=LaunchConfiguration('config_file')),
    ])])
