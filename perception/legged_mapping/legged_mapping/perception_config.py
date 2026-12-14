"""Resolve a perception configuration before starting any launch actions."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch.substitutions import LaunchConfiguration


def perception_config(context, filename):
    config = LaunchConfiguration('config_file').perform(context).strip()
    robot = LaunchConfiguration('robot').perform(context).strip()
    if config:
        path = Path(config).expanduser()
    elif robot:
        share = get_package_share_directory(f'{robot}_description')
        path = Path(share) / 'config' / 'perception' / filename
    else:
        raise ValueError('Pass robot:=<name> or config_file:=<path>')
    if not path.is_file():
        raise FileNotFoundError(f'Missing perception configuration: {path}')
    return str(path.absolute())
