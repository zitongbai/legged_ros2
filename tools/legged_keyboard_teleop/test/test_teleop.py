"""Exercise the ROS node with a private namespace and capture commands locally."""

from time import monotonic
from unittest.mock import Mock, patch
from uuid import uuid4

from legged_keyboard_teleop.dashboard import draw
from legged_keyboard_teleop.keyboard import RL, SIT, ZERO
from legged_keyboard_teleop.main import Teleop
from legged_msgs.msg import RLDiagnostics
import pytest
import rclpy
from sensor_msgs.msg import JointState


@pytest.fixture
def teleop(request):
    namespace = '/test_keyboard_' + uuid4().hex
    rclpy.init(args=['--ros-args', '-r', '__ns:=' + namespace])
    node = Teleop(getattr(request, 'param', 'go2'))
    try:
        assert node.publisher.topic_name == namespace + '/cmd_vel'
        node.publisher.publish = Mock()
        node.controllers.states = {RL: 'active'}
        node.joints(JointState(name=['FL_hip_joint', 'RR_calf_joint']))
        node.diagnostics(RLDiagnostics())
        node.controllers.updated = monotonic()
        yield node
    finally:
        node.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize('reason', ['joint', 'diagnostics', 'manager', 'fault', 'conflict'])
def test_inhibit_and_clear_motion(teleop, reason):
    now = monotonic()
    teleop.handle_key('w', now)
    teleop.tick(now)
    assert teleop.command == (0.5, 0.0, 0.0)
    if reason == 'joint':
        teleop.joint_times.clear()
    elif reason == 'diagnostics':
        teleop.diag_time -= 1
    elif reason == 'manager':
        teleop.controllers.updated -= 2
    elif reason == 'fault':
        teleop.diagnostics(RLDiagnostics(safety_triggered=True, safety_reason='invalid_state'))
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


@pytest.mark.parametrize('teleop, label, endpoints', [
    ('g1', 'G1', [1.65, -1.25, 0.65, -0.65, 1.55, -1.55]),
    ('go2', 'Go2', [1.0, -1.0, 1.0, -1.0, 3.14, -3.14]),
], indirect=['teleop'])
def test_explicit_profile_and_limits(teleop, label, endpoints):
    # Incoming names and counts must never override the requested profile.
    teleop.joints(JointState(name=['waist_yaw_joint', 'left_hip_pitch_joint']))
    teleop.joints(JointState(name=['FL_hip_joint', 'RR_calf_joint']))
    assert teleop.robot == label
    assert teleop.period == 0.05
    now = monotonic()
    for _ in range(12):
        teleop.handle_key('+', now)
    for index, key in enumerate('wsadqe'):
        teleop.handle_key(key, now)
        assert teleop.keys.velocity(now)[index // 2] == endpoints[index]


def test_timeout_stops_between_publications(teleop):
    now = monotonic()
    teleop.period = 1.0
    teleop.handle_key('w', now)
    teleop.tick(now)
    assert teleop.command[0] > 0
    teleop.tick(now + 0.31)
    assert teleop.command == ZERO


@pytest.mark.parametrize('teleop, has_sit', [('g1', False), ('go2', True)], indirect=['teleop'])
def test_sit_shortcut_and_dashboard(teleop, has_sit):
    now = monotonic()
    screen = Mock()
    screen.getmaxyx.return_value = (20, 80)
    with patch('curses.has_colors', return_value=False):
        draw(screen, teleop, now)
    shortcuts = next(call.args[2] for call in screen.addnstr.call_args_list if call.args[0] == 6)
    assert ('2 Sit' in shortcuts) == has_sit
    assert '1 Stand' in shortcuts and '3 RL' in shortcuts and '0 Deactivate' in shortcuts
    teleop.controllers.request = Mock()
    teleop.handle_key('2', now)
    if has_sit:
        teleop.controllers.request.assert_called_once_with(SIT, now)
    else:
        teleop.controllers.request.assert_not_called()
