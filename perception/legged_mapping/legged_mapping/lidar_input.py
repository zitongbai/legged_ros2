"""Translate the incoming point layout and timestamps to FAST-LIO parameters."""

from pathlib import Path

from rclpy.validate_topic_name import validate_topic_name
import yaml


# Type 2 consumes float32 time and uint16 ring. Type 4 expects tag/line instead.
CLOUD_TYPES = {'livox_custom': 1, 'pointcloud2_xyzir_time': 2}
TIME_UNITS = {'s': 0, 'ms': 1, 'us': 2, 'ns': 3}


def sensor_path(localization, selection):
    """Resolve a named sibling profile or an explicit file relative to localization."""
    if not isinstance(selection, str) or not selection.strip():
        raise ValueError('Select a sensor profile with sensors or sensors:=<path>')
    path = Path(selection).expanduser()
    if not path.suffix and len(path.parts) == 1:
        path = Path('..') / 'sensors' / f'{selection}.yaml'
    return Path(localization).parent / path


def fast_lio_inputs(path):
    profile = yaml.safe_load(path.read_text())
    if not isinstance(profile, dict) or not isinstance(profile.get('lidar'), dict):
        raise ValueError(f'{path}: missing lidar mapping')
    lidar = profile['lidar']
    for key in ('cloud_topic', 'imu_topic'):
        topic = lidar.get(key)
        if not isinstance(topic, str) or not topic.strip():
            raise ValueError(f'{path}: missing lidar.{key}')
        validate_topic_name(topic)
    if lidar['cloud_topic'] == lidar['imu_topic']:
        raise ValueError(f'{path}: cloud_topic and imu_topic must differ')
    fmt = lidar.get('cloud_format')
    unit = lidar.get('point_time_unit')
    if fmt not in CLOUD_TYPES:
        raise ValueError(f'{path}: unsupported cloud_format {fmt!r}')
    if unit not in TIME_UNITS or (fmt == 'livox_custom' and unit != 'ns'):
        raise ValueError(f'{path}: invalid point_time_unit {unit!r} for {fmt}')
    lines, rate = lidar.get('scan_lines'), lidar.get('scan_rate')
    if type(lines) is not int or not 1 <= lines <= 128:
        raise ValueError(f'{path}: scan_lines must be an integer in [1, 128]')
    if type(rate) is not int or rate <= 0:
        raise ValueError(f'{path}: scan_rate must be a positive integer')
    return {
        'common.lid_topic': lidar['cloud_topic'],
        'common.imu_topic': lidar['imu_topic'],
        'preprocess.lidar_type': CLOUD_TYPES[fmt],
        'preprocess.timestamp_unit': TIME_UNITS[unit],
        'preprocess.scan_line': lines,
        'preprocess.scan_rate': rate,
        'feature_extract_enable': False,
    }
