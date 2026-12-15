from types import SimpleNamespace
from unittest.mock import Mock

from controller_manager_msgs.srv import SwitchController
from legged_teleop.controller_client import Controllers
from legged_teleop.keyboard import (
    Keyboard, ZERO, switch_plan,
)
import pytest


STAND = 'stand_static_controller'
SIT = 'sit_static_controller'
RL = 'rl_controller'
MOTION = (STAND, SIT, RL)


def keyboard(**overrides):
    settings = dict(
        timeout=0.3, default_gear=5, max_gear=10, defaults=[0.5, 0.3, 0.5],
        ranges=[(-1, 1), (-0.6, 0.6), (-1, 1)],
        bindings={STAND: '1', SIT: '2', RL: '3', 'off': '0'})
    return Keyboard(**{**settings, **overrides})


@pytest.mark.parametrize('key,expected', [
    ('w', (0.5, 0, 0)), ('s', (-0.5, 0, 0)),
    ('a', (0, 0.3, 0)), ('d', (0, -0.3, 0)),
    ('q', (0, 0, 0.5)), ('e', (0, 0, -0.5)),
])
def test_directions_and_timeout(key, expected):
    keys = keyboard()
    keys.press(key, 1.0)
    assert keys.velocity(1.1) == expected
    keys.press(key, 1.2)
    assert keys.velocity(1.4) == expected
    keys.press('+', 1.45)
    assert keys.velocity(1.51) == ZERO


def test_speed_limits_and_stop():
    keys = keyboard()
    for _ in range(15):
        keys.press('=', 1.0)
    keys.press('w', 1.0)
    assert keys.velocity(1.1) == (1, 0, 0)
    for _ in range(15):
        keys.press('-', 1.1)
    keys.stop()
    keys.press('d', 1.2)
    assert keys.velocity(1.3) == pytest.approx((0, -0.06, 0))
    keys.press(' ', 1.31)
    assert keys.velocity(1.32) == ZERO


def test_independent_gears_and_opposing_keys():
    keys = keyboard(ranges=[(-0.2, 1.5), (-0.6, 0.6), (-1, 1)])
    for key in 'waq':
        keys.press(key, 1.0)
    assert keys.velocity(1.0) == (0.5, 0.3, 0.5)
    keys.press('-', 1.0)
    assert keys.velocity(1.0) == pytest.approx((0.4, 0.24, 0.5))
    for _ in range(12):
        keys.press(']', 1.0)
    assert keys.velocity(1.0) == pytest.approx((0.4, 0.24, 1.0))
    for _ in range(12):
        keys.press('[', 1.0)
    assert keys.velocity(1.0) == pytest.approx((0.4, 0.24, 0.1))
    for key in 'sde':
        keys.press(key, 1.0)
    assert keys.velocity(1.0) == ZERO
    keys.refresh({'w', 'd', 'q'}, 1.1)
    assert keys.velocity(1.1) == pytest.approx((0.4, -0.24, 0.1))
    keys.press(' ', 1.1)
    assert not keys.pressed


def test_independent_expiry_and_release():
    keys = keyboard()
    keys.press('w', 1.0)
    keys.press('e', 1.2)
    assert keys.velocity(1.25) == (0.5, 0, -0.5)
    assert keys.velocity(1.31) == (0, 0, -0.5)
    keys.refresh({'w', 'e', 'd'}, 1.4)
    assert keys.velocity(1.6) == (0, 0, -0.5)
    keys.refresh({'e'}, 1.8)
    assert keys.velocity(1.8) == ZERO


def test_switch_only_managed_controllers():
    states = {STAND: 'active', SIT: 'inactive', RL: 'inactive',
              'joint_state_broadcaster': 'active', 'imu_state_broadcaster': 'active'}
    assert switch_plan(states, STAND, MOTION) == ([], [])
    assert switch_plan(states, RL, MOTION) == ([RL], [STAND])
    assert switch_plan(states, None, MOTION) == ([], [STAND])
    with pytest.raises(ValueError):
        switch_plan({RL: 'unconfigured'}, RL, MOTION)
    with pytest.raises(ValueError):
        switch_plan({}, SIT, MOTION)


def test_switch_requires_fresh_list_after_response():
    node = Mock()
    listing, switch = Mock(), Mock()
    node.create_client.side_effect = [listing, switch]
    node.keys.motion = MOTION
    ctrl = Controllers(node)
    ctrl.states = {STAND: 'active', RL: 'inactive'}
    ctrl.updated = 1.0
    ctrl.poll(1.0)
    ctrl.request(RL, 1.1)
    listing.remove_pending_request.assert_called_once()
    request = switch.call_async.call_args.args[0]
    assert request.activate_controllers == [RL]
    assert request.deactivate_controllers == [STAND]
    assert request.strictness == SwitchController.Request.STRICT
    switch.call_async.return_value.exception.return_value = None
    switch.call_async.return_value.result.return_value.ok = True
    ctrl.poll(1.2)
    assert not ctrl.fresh(1.2)
    reply = listing.call_async.return_value
    reply.exception.return_value = None
    reply.result.return_value.controller = [SimpleNamespace(name=RL, state='active')]
    ctrl.poll(1.3)
    assert ctrl.fresh(1.3)
    assert ctrl.states == {RL: 'active'}
    assert not ctrl.fresh(2.5)


def test_switch_timeout_allows_new_list():
    node = Mock()
    node.create_client.side_effect = [Mock(), Mock()]
    node.keys.motion = MOTION
    ctrl = Controllers(node)
    ctrl.updated = 1.0
    ctrl.states = {STAND: 'inactive'}
    ctrl.request(STAND, 1.0)
    ctrl.pending.done.return_value = False
    ctrl.poll(4.1)
    assert not ctrl.switching and not ctrl.fresh(4.1)
    assert ctrl.message == 'Switch timed out'
    ctrl.listing.call_async.assert_called_once()


@pytest.mark.parametrize('invalid', [
    {'default_gear': 0}, {'max_gear': 5}, {'timeout': 0},
    {'defaults': [1, 1, float('nan')]},
    {'ranges': [(0, 1), (-1, 1), (-1, 1)]},
    {'ranges': [(-1, float('inf')), (-1, 1), (-1, 1)]},
    {'bindings': {STAND: '1', SIT: '1', RL: '3', 'off': '0'}},
    {'bindings': {STAND: 'W', SIT: '2', RL: '3', 'off': '0'}},
])
def test_reject_invalid_settings(invalid):
    with pytest.raises(ValueError):
        keyboard(**invalid)


def test_custom_gears_asymmetric_limits_and_bindings():
    keys = keyboard(default_gear=2, max_gear=4, ranges=[(-0.2, 1.5), (-1, 1), (-1, 1)],
                    bindings={STAND: '4', SIT: '5', RL: '6', 'off': '7'})
    assert keys.modes == {'4': STAND, '5': SIT, '6': RL, '7': None}
    keys.press('s', 1.0)
    assert keys.velocity(1.1)[0] == -0.2
    keys.stop()
    keys.press('w', 1.1)
    keys.press('+', 1.1)
    assert keys.velocity(1.2)[0] == 1.0
    keys.press('+', 1.2)
    assert keys.velocity(1.3)[0] == 1.5


def test_named_controllers():
    keys = keyboard(bindings={'amp_controller': '3', 'evolution_controller': '4', 'off': '0'})
    states = {'amp_controller': 'active', 'evolution_controller': 'inactive'}
    assert switch_plan(states, keys.modes['4'], keys.motion) == (
        ['evolution_controller'], ['amp_controller'])
    with pytest.raises(ValueError):
        keyboard(bindings={'joint_state_broadcaster': '3', 'off': '0'})
