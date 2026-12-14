"""Simulate Unitree's inverted switch/status convention without any robot access."""

from pathlib import Path
import sys
from unittest.mock import Mock

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from unitree_lidar import manage  # noqa: E402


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
