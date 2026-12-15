"""Keyboard commands shared by both robots. All time values are monotonic seconds."""

from math import isfinite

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
        self.motion = tuple(name for name in bindings if name != 'off')
        if 'off' not in bindings or not self.motion or any(
                not name.isidentifier() or name.endswith('_broadcaster') for name in self.motion):
            raise ValueError('Expected motion controllers and off')
        self.modes = {}
        for name, key in bindings.items():
            if not isinstance(key, str) or len(key) != 1 or not key.isascii() or not key.isalnum():
                raise ValueError(f'Expected one letter or digit for controller_bindings.{name}')
            key = key.lower()
            if key in self.modes or key in DIRECTIONS:
                raise ValueError(f'Conflicting key binding {key}')
            self.modes[key] = None if name == 'off' else name
        self.timeout = timeout
        self.linear_gear = self.angular_gear = self.default_gear = default_gear
        self.max_gear = max_gear
        self.defaults = defaults
        self.ranges = ranges
        self.stop()

    def stop(self):
        self.pressed = {}

    def press(self, key, now):
        if key in DIRECTIONS:
            self.pressed[key] = now + self.timeout
        elif key in ('+', '=', '-'):
            step = -1 if key == '-' else 1
            self.linear_gear = max(1, min(self.max_gear, self.linear_gear + step))
        elif key in ('[', ']'):
            step = -1 if key == '[' else 1
            self.angular_gear = max(1, min(self.max_gear, self.angular_gear + step))
        elif key == ' ' or key in self.modes:
            self.stop()

    def refresh(self, held, now):
        """Only extend an unexpired direction previously received from this terminal."""
        self.pressed = {k: now + self.timeout for k, expiry in self.pressed.items()
                        if k in held and now < expiry}

    def speed(self, axis, side):
        gear = self.angular_gear if axis == 2 else self.linear_gear
        limit = self.ranges[axis][side]
        base = min(self.defaults[axis], abs(limit)) * (1 if side else -1)
        if gear <= self.default_gear:
            return base * (gear / self.default_gear)
        if gear == self.max_gear:
            return limit
        fraction = (gear - self.default_gear) / (self.max_gear - self.default_gear)
        return base + (limit - base) * fraction

    def velocity(self, now):
        signs = [0, 0, 0]
        for key, expiry in tuple(self.pressed.items()):
            if now >= expiry:
                del self.pressed[key]
                continue
            axis, side = DIRECTIONS[key]
            signs[axis] += 1 if side else -1
        # Cancel opposed keys before applying the robot's asymmetric limits.
        return tuple(self.speed(i, int(sign > 0)) if sign else 0.0
                     for i, sign in enumerate(signs))


def switch_plan(states, target, motion):
    """Only switch known motion controllers. Leave all broadcasters untouched."""
    if target is not None and target not in motion:
        raise ValueError(f'{target} not configured')
    if target is not None and states.get(target) not in ('active', 'inactive'):
        raise ValueError(f'{target} unavailable')
    active = [name for name in motion if states.get(name) == 'active']
    start = [target] if target and target not in active else []
    return start, [name for name in active if name != target]
