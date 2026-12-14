"""Simulate Unitree's inverted switch/status convention without any robot access."""

from pathlib import Path
import sys
from unittest.mock import Mock, patch

import pytest
from unitree_api.msg import Response

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from unitree_lidar import manage, RobotState, SERVICE_LIST, SERVICE_SWITCH  # noqa: E402


@pytest.mark.parametrize('command, before, switch', [('disable', 0, 0), ('enable', 1, 1)])
def test_only_lidar_is_switched(command, before, switch):
    other = {'name': 'unitree_slam', 'status': 1, 'protect': 0}
    entry = {'name': 'lidar_driver', 'status': before, 'protect': 0}
    after = dict(entry, status=1 - before)
    call = Mock(side_effect=[[other, entry], after, [other, after]])
    assert manage(call, command) == after
    assert [c.args for c in call.call_args_list] == [
        (1003,), (1001, {'name': 'lidar_driver', 'switch': switch}), (1003,)]


@pytest.mark.parametrize('command, state', [('status', 1), ('disable', 1), ('enable', 0)])
def test_no_redundant_switch(command, state):
    call = Mock(return_value=[{'name': 'lidar_driver', 'status': state, 'protect': 0}])
    assert manage(call, command)['status'] == state
    call.assert_called_once_with(1003)


def test_protected_missing_and_unconfirmed():
    entry = {'name': 'lidar_driver', 'status': 0, 'protect': 0}
    for response in ([], [entry, entry], [dict(entry, protect=1)], [dict(entry, status=5)]):
        call = Mock(return_value=response)
        with pytest.raises(RuntimeError):
            manage(call, 'disable')
        call.assert_called_once_with(1003)
    call = Mock(side_effect=[[entry], {}, [entry]])
    with pytest.raises(RuntimeError, match='not confirmed'):
        manage(call, 'disable')


@pytest.mark.parametrize('api_id, attempts', [(SERVICE_LIST, 3), (SERVICE_SWITCH, 1)])
def test_only_list_retries_on_missing_response(api_id, attempts):
    node = Mock()
    node.count_publishers.return_value = 1
    with patch('unitree_lidar.time') as clock, patch('unitree_lidar.rclpy.spin_once'):
        clock.monotonic.side_effect = range(100)
        clock.monotonic_ns.side_effect = range(100)
        with pytest.raises(RuntimeError, match='timed out'):
            RobotState.call(node, api_id)
    ids = [c.args[0].header.identity.id for c in node.pub.publish.call_args_list]
    assert len(ids) == len(set(ids)) == attempts


def test_list_recovers_from_lost_first_response():
    node = Mock()
    node.count_publishers.return_value = 1

    def respond(request):
        if node.pub.publish.call_count == 2:
            reply = Response()
            reply.header.identity = node.pub.publish.call_args_list[0].args[0].header.identity
            RobotState.receive(node, reply)
            assert node.reply is None
            reply.header.identity = request.header.identity
            reply.data = '[]'
            RobotState.receive(node, reply)

    node.pub.publish.side_effect = respond
    with patch('unitree_lidar.time') as clock:
        clock.monotonic.side_effect = range(100)
        clock.monotonic_ns.side_effect = range(100)
        assert RobotState.call(node, SERVICE_LIST) == []
    assert node.pub.publish.call_count == 2
