"""Exercise the ROS node with a private namespace and capture commands locally."""

from pathlib import Path
from time import monotonic
from unittest.mock import Mock, patch
from uuid import uuid4

from legged_teleop.terminal.dashboard import draw, fit
from legged_teleop.terminal.key_state import local_keys
from legged_teleop.keyboard import ZERO
from legged_teleop.control import Teleop
from legged_msgs.msg import RLDiagnostics
import pytest
import rclpy
from sensor_msgs.msg import JointState


SIT = 'sit_static_controller'
RL = 'rl_controller'


@pytest.fixture
def teleop(request):
    namespace = '/test_keyboard_' + uuid4().hex
    robot = getattr(request, 'param', 'go2')
    config = Path(__file__).resolve().parents[3] / 'robots' / f'{robot}_description' / 'config'
    rclpy.init(args=['--ros-args', '-r', '__ns:=' + namespace, '--params-file',
                     str(config / 'keyboard_teleop.yaml')])
    request.addfinalizer(rclpy.shutdown)
    node = Teleop()
    try:
        assert node.robot.lower() == robot
        assert node.publisher.topic_name == namespace + '/cmd_vel'
        node.publisher.publish = Mock()
        controller = 'amp_controller' if robot == 'g1' else RL
        node.controllers.states = {controller: 'active'}
        node.joints(JointState(name=['FL_hip_joint', 'RR_calf_joint']))
        node.diagnostics(controller, RLDiagnostics())
        node.controllers.updated = monotonic()
        yield node
    finally:
        node.destroy_node()


@pytest.mark.parametrize('reason', ['joint', 'diagnostics', 'manager', 'fault', 'conflict'])
def test_inhibit_and_clear_motion(teleop, reason):
    now = monotonic()
    teleop.handle_key('w', now)
    teleop.tick(now)
    assert teleop.command == (0.5, 0.0, 0.0)
    if reason == 'joint':
        teleop.joint_times.clear()
    elif reason == 'diagnostics':
        teleop.diag_time[RL] -= 1
    elif reason == 'manager':
        teleop.controllers.updated -= 2
    elif reason == 'fault':
        teleop.diagnostics(RL, RLDiagnostics(safety_triggered=True, safety_reason='invalid_state'))
    else:
        teleop.count_publishers = Mock(return_value=2)
    teleop.tick(now + 0.11)
    assert teleop.blocked(now + 0.11)
    assert teleop.command == ZERO
    assert teleop.publisher.publish.call_args.args[0].linear.x == 0.0
    teleop.handle_key('w', now + 0.12)
    assert teleop.keys.velocity(now + 0.13) == ZERO


def test_switch_stops_before_request(teleop):
    now = monotonic()
    teleop.handle_key('q', now)
    teleop.tick(now)
    assert teleop.command[2] > 0
    teleop.controllers.request = Mock()
    teleop.handle_key('1', now + 0.01)
    assert teleop.command == ZERO
    assert teleop.keys.velocity(now + 0.02) == ZERO
    teleop.controllers.request.assert_called_once_with('stand_static_controller', now + 0.01)


@pytest.mark.parametrize('teleop', ['g1', 'go2'], indirect=True)
def test_robot_profile_and_shortcuts(teleop):
    now = monotonic()
    # Incoming state messages must never change the selected robot profile.
    label = teleop.robot
    teleop.joints(JointState(name=['waist_yaw_joint', 'FL_hip_joint']))
    assert teleop.robot == label
    teleop.keys.linear_gear = teleop.keys.angular_gear = teleop.keys.max_gear
    for axis, pair in enumerate(('sw', 'da', 'eq')):
        for side, key in enumerate(pair):
            teleop.keys.stop()
            teleop.handle_key(key, now)
            assert teleop.keys.velocity(now)[axis] == teleop.keys.ranges[axis][side]
    teleop.controllers.request = Mock()
    teleop.handle_key('2', now)
    if label == 'Go2':
        teleop.controllers.request.assert_called_once_with(SIT, now)
    else:
        teleop.controllers.request.assert_not_called()


def test_language_toggle_preserves_motion(teleop):
    now = monotonic()
    screen = Mock()
    screen.getmaxyx.return_value = (20, 80)
    teleop.handle_key('w', now)
    with patch('curses.has_colors', return_value=False):
        for title in ('键盘遥控', 'KEYBOARD TELEOP'):
            teleop.handle_key('\t', now)
            screen.reset_mock()
            draw(screen, teleop, now)
            assert any(title in call.args[2] for call in screen.addnstr.call_args_list)
    assert fit(' A中文', 5, True) == ' A中 '
    assert teleop.keys.velocity(now) == (0.5, 0, 0)


def test_release_one_axis_before_next_publish(teleop):
    now = monotonic()
    teleop.key_state = Mock()
    teleop.key_state.held.side_effect = [{'w', 'q'}, {'w'}, set()]
    for key in 'wq':
        teleop.handle_key(key, now)
    teleop.tick(now)
    assert teleop.command == (0.5, 0, 0.5)
    teleop.tick(now + 0.01)
    assert teleop.command == (0.5, 0, 0)
    teleop.tick(now + 0.02)
    assert teleop.command == ZERO


@pytest.mark.parametrize('remote', ['SSH_CONNECTION', 'TMUX', 'STY'])
def test_remote_terminal_avoids_x11(remote):
    with patch.dict('os.environ', {'DISPLAY': ':1', 'XDG_SESSION_TYPE': 'x11', remote: '1'},
                    clear=True), patch('legged_teleop.terminal.key_state.X11Keys') as x11:
        assert local_keys() is None
        x11.assert_not_called()


def test_x11_release_stop_and_focus(teleop):
    # Fake the display so tests can run on headless CI without reading desktop input.
    lib = Mock()
    lib.XKeysymToKeycode.side_effect = lambda display, symbol: symbol
    focus = 10
    down = set('wqe')

    def get_focus(display, window, revert):
        window._obj.value = focus

    def query(display, bits):
        for key in down:
            bits[ord(key) // 8] |= 1 << (ord(key) % 8)

    lib.XGetInputFocus.side_effect = get_focus
    lib.XQueryKeymap.side_effect = query
    with patch.dict('os.environ', {'DISPLAY': ':1', 'XDG_SESSION_TYPE': 'x11'}, clear=True), \
            patch('ctypes.CDLL', return_value=lib):
        teleop.key_state = local_keys()
    now = monotonic()
    for key in 'wq':
        teleop.handle_key(key, now)
    teleop.tick(now)
    # E was never received by the terminal. It must not cancel Q.
    assert teleop.command == (0.5, 0, 0.5)
    teleop.handle_key(' ', now)
    teleop.handle_key('w', now + 0.01)
    teleop.tick(now + 0.06)
    assert teleop.command == ZERO
    down.clear()
    teleop.tick(now + 0.07)
    down.add('w')
    teleop.handle_key('w', now + 0.08)
    teleop.tick(now + 0.12)
    assert teleop.command == (0.5, 0, 0)
    focus = 20
    teleop.tick(now + 0.13)
    assert teleop.command == ZERO
    teleop.key_state.close()
    lib.XCloseDisplay.assert_called_once()


def test_timeout_stops_between_publications(teleop):
    now = monotonic()
    teleop.period = 1.0
    teleop.handle_key('w', now)
    teleop.tick(now)
    assert teleop.command[0] > 0
    teleop.tick(now + 0.31)
    assert teleop.command == ZERO


def test_separate_diagnostics(teleop):
    teleop.velocity = ['amp_controller', 'evolution_controller']
    teleop.keys.motion = tuple(teleop.velocity)
    teleop.controllers.states = {'amp_controller': 'active'}
    assert teleop.blocked(monotonic())
    teleop.diagnostics('amp_controller', RLDiagnostics())
    assert not teleop.blocked(monotonic())
    teleop.controllers.states = {'evolution_controller': 'active'}
    assert teleop.blocked(monotonic())
    teleop.diagnostics('evolution_controller', RLDiagnostics())
    assert not teleop.blocked(monotonic())
    teleop.controllers.states['amp_controller'] = 'active'
    assert teleop.blocked(monotonic())


@pytest.mark.parametrize('teleop', ['g1'], indirect=True)
@pytest.mark.parametrize('outcome', ['ready', 'invalid', 'unavailable', 'late', 'stop', 'off'])
def test_perception_before_switch(teleop, outcome):
    target = 'evolution_controller'
    assert set(teleop.checks) == {target}
    client = teleop.checks[target] = Mock()
    client.service_is_ready.return_value = outcome != 'unavailable'
    future = client.call_async.return_value
    future.exception.return_value = None
    future.result.return_value.success = outcome != 'invalid'
    future.result.return_value.message = 'invalid_scan'
    teleop.controllers.request = Mock()
    now = monotonic()
    teleop.handle_key('4', now)
    teleop.controllers.request.assert_not_called()
    if outcome in ('stop', 'off'):
        teleop.handle_key(' ' if outcome == 'stop' else '0', now)
    end = now + (0.2 if outcome == 'late' else 0.02)
    teleop.tick(end)
    if outcome == 'ready':
        teleop.controllers.request.assert_called_once_with(target, end)
    elif outcome == 'off':
        teleop.controllers.request.assert_called_once_with(None, now)
    else:
        teleop.controllers.request.assert_not_called()
    assert teleop.check is None
