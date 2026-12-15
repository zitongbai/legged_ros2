"""Compose the same ros2_control layers and initial states for every backend."""

from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
import yaml


LAYERS = {
    'broadcasters_only': ('broadcasters',),
    'static': ('broadcasters', 'static'),
    'rl': ('broadcasters', 'static', 'rl'),
}


def goal_argument():
    return DeclareLaunchArgument('goal_source', default_value='pose', choices=['pose', 'cmd_vel'])


def controller_layers(directory, mode):
    """Keep ROS parameter files intact. Only the broadcaster layer starts active."""
    files = [directory / f'{layer}.yaml' for layer in LAYERS[mode]]
    controllers = {}
    for path in files:
        params = yaml.safe_load(path.read_text())['controller_manager']['ros__parameters']
        for name, config in params.items():
            if not isinstance(config, dict) or 'type' not in config:
                continue
            if name in controllers:
                raise ValueError(f'Duplicate controller {name} in {controllers[name]} and {path}')
            controllers[name] = path
    motion = {name for name, path in controllers.items() if path != files[0]}
    spawners = []
    for name in controllers:
        args = [name, '-c', '/controller_manager']
        if name in motion:
            args.append('--inactive')
        spawners.append(Node(package='controller_manager', executable='spawner', arguments=args))
    return files, motion, spawners


def goal_adapter(directory, source, *, sim_time=None):
    if source != 'cmd_vel':
        return []
    profile = directory.parent / 'goal_teleop.yaml'
    params = [str(profile)] if profile.exists() else []
    if sim_time is not None:
        params.append({'use_sim_time': sim_time})
    return [Node(package='legged_teleop', executable='velocity_to_goal_node', parameters=params)]
