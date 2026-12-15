"""Check Xacro expansion, controller selection and read-only bringup."""

from xml.etree import ElementTree

from legged_description.controllers import controller_layers
from legged_description.launch import share
import pytest


def test_read_only_broadcasters(plan, package):
    entry = 'bringup_broadcasters'
    nodes = plan(package, entry)
    assert [name for name, _ in nodes] == [
        'ros2_control_node', 'robot_state_publisher', 'spawner', 'spawner']
    model, config = nodes[0][1]
    assert config == share(package) / 'config/ros2_control/broadcasters.yaml'
    xml = ElementTree.fromstring(model['robot_description'])
    assert xml.find(".//param[@name='enable_lowlevel_write']").text.lower() == 'false'
    # Passing mode='rl' must stay pinned to broadcasters and never bypass read-only rejection.
    forced = plan(package, entry, mode='rl')
    assert forced[0][1][1] == share(package) / 'config/ros2_control/broadcasters.yaml'
    plan(package, entry, reject=True, enable_lowlevel_write='true', mode='rl')


@pytest.mark.parametrize('entry', ['bringup_static', 'bringup_rl'])
def test_motion_entry_opt_in(plan, package, entry):
    for args, expected in [({}, 'false'), ({'enable_lowlevel_write': 'true'}, 'true')]:
        nodes = dict(plan(package, entry, **args))
        assert package.removesuffix('_description') + '_joy_bridge_node' in nodes
        model, *_ = nodes['ros2_control_node']
        xml = ElementTree.fromstring(model['robot_description'])
        assert xml.find(".//param[@name='enable_lowlevel_write']").text.lower() == expected


@pytest.mark.parametrize('mode', ['broadcasters', 'static', 'rl'])
def test_controller_layers(plan, package, mode):
    nodes = plan(package, 'bringup_' + mode)
    directory = share(package) / 'config/ros2_control'
    layers = ['broadcasters']
    motion = {}
    if mode != 'broadcasters':
        layers.append('static')
        motion['stand_static_controller'] = 1
        if package == 'go2_description':
            motion['sit_static_controller'] = 2
    if mode == 'rl':
        layers.append('rl')
        motion['rl_controller'] = 3
    configs = dict(nodes)['ros2_control_node'][1:]
    assert list(configs) == [directory / f'{layer}.yaml' for layer in layers]
    spawners = [(args[0], '--inactive' in args) for name, args in nodes if name == 'spawner']
    assert spawners == [('joint_state_broadcaster', False), ('imu_state_broadcaster', False),
                        *((name, True) for name in motion)]
    if motion:
        teleop, = dict(nodes)['joystick_teleop_node']
        bindings = {k.removeprefix('controller_bindings.'): v for k, v in teleop.items()
                    if k.startswith('controller_bindings.')}
        assert bindings == {**motion, 'off': 9}


def test_reject_duplicate_controller(tmp_path):
    config = share('g1_description') / 'config/ros2_control/static.yaml'
    for layer in ['broadcasters', 'static']:
        (tmp_path / f'{layer}.yaml').write_text(config.read_text())
    with pytest.raises(ValueError, match='Duplicate controller stand_static_controller'):
        controller_layers(tmp_path, 'static')


def test_view_robot(plan, package):
    nodes = plan(package, 'view_robot', gui='false')
    assert [name for name, _ in nodes] == ['robot_state_publisher']
    assert ElementTree.fromstring(nodes[0][1][0]['robot_description']).tag == 'robot'


def test_goal_source(plan):
    fixed = dict(plan('g1_description', 'bringup_rl'))
    assert fixed['ros2_control_node'][0]['goal_source'] == 'pose'
    assert 'velocity_to_goal_node' not in fixed
    stream = dict(plan('g1_description', 'bringup_rl', goal_source='cmd_vel',
                       enable_teleop='false'))
    assert stream['ros2_control_node'][0]['goal_source'] == 'cmd_vel'
    assert 'joystick_teleop_node' not in stream
    profile, = stream['velocity_to_goal_node']
    assert profile == share('g1_description') / 'config/goal_teleop.yaml'
    plan('g1_description', 'bringup_rl', goal_source='both', reject=True)


def test_keyboard_launch(plan, package, tmp_path):
    entry = 'keyboard_teleop'
    (executable, params), = plan(package, entry)
    assert executable == 'keyboard_teleop'
    config, = params
    assert config == share(package) / 'config/keyboard_teleop.yaml'
    custom = tmp_path / 'keyboard.yaml'
    plan(package, entry, config_file=str(custom), reject=True)
    custom.write_text(config.read_text())
    (_, params), = plan(package, entry, config_file=str(custom), key_timeout_s='0.6')
    assert tuple(params) == (custom, {'key_timeout_s': 0.6})
    (_, params), = plan(package, entry, language='zh', input_mode='terminal')
    assert tuple(params) == (config, {'language': 'zh'}, {'input_mode': 'terminal'})
