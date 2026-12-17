"""Check releases of terminal-issued movement commands on a local X11 desktop."""

import ctypes as ct
import os

from ..keyboard import DIRECTIONS


class X11Keys:
    def __init__(self):
        lib = ct.CDLL('libX11.so.6')
        lib.XOpenDisplay.argtypes = [ct.c_char_p]
        lib.XOpenDisplay.restype = ct.c_void_p
        lib.XCloseDisplay.argtypes = [ct.c_void_p]
        lib.XKeysymToKeycode.argtypes = [ct.c_void_p, ct.c_ulong]
        lib.XKeysymToKeycode.restype = ct.c_ubyte
        lib.XGetInputFocus.argtypes = [ct.c_void_p, ct.POINTER(ct.c_ulong), ct.POINTER(ct.c_int)]
        lib.XQueryKeymap.argtypes = [ct.c_void_p, ct.POINTER(ct.c_ubyte)]
        self.lib = lib
        self.display = lib.XOpenDisplay(None)
        if not self.display:
            raise OSError('X11 display unavailable')
        self.codes = {key: lib.XKeysymToKeycode(self.display, ord(key)) for key in DIRECTIONS}
        if not all(self.codes.values()):
            self.close()
            raise OSError('Missing directional keycodes')
        self.focus = None
        self.inhibited = set()

    def close(self):
        self.lib.XCloseDisplay(self.display)

    def held(self, candidates):
        # Auto-repeat must not restart motion after Space or a controller switch.
        candidates = self.inhibited.union(candidates)
        if not candidates:
            self.focus = None
            return set()
        window = ct.c_ulong()
        revert = ct.c_int()
        self.lib.XGetInputFocus(self.display, ct.byref(window), ct.byref(revert))
        if self.focus is None:
            self.focus = window.value
        if window.value <= 1 or window.value != self.focus:
            self.focus = None
            self.inhibited.clear()
            return set()
        # No event hooks. Inspect only direction keys already delivered by curses.
        bits = (ct.c_ubyte * 32)()
        self.lib.XQueryKeymap(self.display, bits)
        down = {key for key in candidates
                if bits[self.codes[key] // 8] & (1 << (self.codes[key] % 8))}
        self.inhibited.intersection_update(down)
        return down - self.inhibited


def local_keys():
    if (os.environ.get('XDG_SESSION_TYPE') != 'x11'
            or not os.environ.get('DISPLAY', '').startswith(':')
            or any(os.environ.get(k) for k in ('SSH_CONNECTION', 'SSH_TTY', 'TMUX', 'STY'))):
        return None
    try:
        return X11Keys()
    except OSError:
        return None
