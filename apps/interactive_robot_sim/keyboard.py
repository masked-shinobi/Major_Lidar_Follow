"""Continuous target input in physical units."""

import math

from .worlds import TARGET

STOP = (0., 0.)
FORWARD = 0.40
TURN = 1.15


def command_pair(pair):
    if len(pair) != 2:
        raise ValueError("Expected target speed and turn rate")
    for value, lo, hi in zip(pair, TARGET["vel_min"], TARGET["vel_max"], strict=True):
        if type(value) not in (int, float) or not math.isfinite(value) or not lo <= value <= hi:
            raise ValueError("Outside target velocity limits")
    return tuple(map(float, pair))


class Keyboard:
    def __init__(self):
        self.held = set()

    def clear(self):
        self.held.clear()

    def press(self, key):
        self.held.add(key)

    def release(self, key):
        self.held.discard(key)

    def command(self):
        if self.held.intersection(("space", "s", "down")):
            return STOP
        go = bool(self.held.intersection(("w", "up")))
        left = bool(self.held.intersection(("a", "left")))
        right = bool(self.held.intersection(("d", "right")))
        return command_pair((FORWARD * go, TURN * (left - right)))
