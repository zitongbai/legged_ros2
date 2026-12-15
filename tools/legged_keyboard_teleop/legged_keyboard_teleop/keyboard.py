"""Keyboard commands shared by both robots. All time values are monotonic seconds."""

from math import isfinite

STAND = 'stand_static_controller'
SIT = 'sit_static_controller'
RL = 'rl_controller'
MOTION = (STAND, SIT, RL)
ZERO = (0.0, 0.0, 0.0)
AXES = ('lin_vel_x', 'lin_vel_y', 'ang_vel_z')
# Axis and endpoint index (0 = negative, 1 = positive).
DIRECTIONS = {
    'w': (0, 1), 's': (0, 0), 'a': (1, 1), 'd': (1, 0), 'q': (2, 1), 'e': (2, 0),
}


class Keyboard:
    def __init__(self, timeout, default_gear, max_gear, defaults, ranges, bindings):
        if not 0.05 <= timeout <= 1.0:
            raise ValueError('key_timeout_s must be between 0.05 and 1.0')
        if not (type(default_gear) is int and type(max_gear) is int
                and 1 <= default_gear < max_gear):
            raise ValueError('Expected 1 <= default_gear < max_gear')
        if len(defaults) != 3 or any(not isfinite(v) or v <= 0 for v in defaults):
            raise ValueError('cmd_vel.default needs three positive finite speeds')
        for axis, pair in zip(AXES, ranges):
            if len(pair) != 2 or not all(map(isfinite, pair)) or not pair[0] < 0 < pair[1]:
                raise ValueError(f'Invalid cmd_vel.range.{axis}, expected [negative, positive]')
        if not {STAND, RL, 'off'} <= bindings.keys() <= {*MOTION, 'off'}:
            raise ValueError('Expected stand, RL and off bindings, with optional sit')
        self.modes = {}
        for name in (*MOTION, 'off'):
            if name not in bindings:
                continue
            key = bindings[name]
            if not isinstance(key, str) or len(key) != 1 or not key.isascii() or not key.isalnum():
                raise ValueError(f'Expected one letter or digit for controller_bindings.{name}')
            key = key.lower()
            if key in self.modes or key in DIRECTIONS:
                raise ValueError(f'Conflicting key binding {key}')
            self.modes[key] = None if name == 'off' else name
        self.timeout = timeout
        self.gear = self.default_gear = default_gear
        self.max_gear = max_gear
        self.defaults = defaults
        self.ranges = ranges
        self.stop()

    def stop(self):
        self.direction = None
        self.expires = 0.0

    def press(self, key, now):
        if key in DIRECTIONS:
            self.direction = DIRECTIONS[key]
            self.expires = now + self.timeout
        elif key in ('+', '='):
            self.gear = min(self.max_gear, self.gear + 1)
        elif key == '-':
            self.gear = max(1, self.gear - 1)
        elif key == ' ' or key in self.modes:
            self.stop()

    def velocity(self, now):
        if now >= self.expires:
            self.stop()
        if self.direction is None:
            return ZERO
        axis, side = self.direction
        limit = self.ranges[axis][side]
        # Interpolate through the default speed, respecting asymmetric endpoints.
        base = min(self.defaults[axis], abs(limit)) * (1 if side else -1)
        if self.gear <= self.default_gear:
            value = base * (self.gear / self.default_gear)
        else:
            fraction = (self.gear - self.default_gear) / (self.max_gear - self.default_gear)
            value = base + (limit - base) * fraction
        result = list(ZERO)
        result[axis] = limit if self.gear == self.max_gear else value
        return tuple(result)


def switch_plan(states, target):
    """Only switch known motion controllers. Leave all broadcasters untouched."""
    if target is not None and states.get(target) not in ('active', 'inactive'):
        raise ValueError(f'{target} unavailable')
    active = [name for name in MOTION if states.get(name) == 'active']
    start = [target] if target and target not in active else []
    return start, [name for name in active if name != target]
