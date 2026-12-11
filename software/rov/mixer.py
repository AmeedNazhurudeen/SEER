"""Six-thruster mixer.

Frame: x forward, y left, z up. surge+ forward, sway+ left, heave+ up,
yaw+ counter-clockwise from above, roll+ left side up.
Horizontal thrusters sit at the four corners with axes at 45 deg (an "X"):
  FL axis points forward-right, FR forward-left, RL forward-left, RR forward-right.
"""
from . import config


def _clamp(x, lo=-1.0, hi=1.0):
    return max(lo, min(hi, x))


def mix(surge=0.0, sway=0.0, heave=0.0, yaw=0.0, roll=0.0):
    """Return six normalised thrust values in [-1, 1], order config.THRUSTERS.

    If the combined demand exceeds 1.0 on any thruster, all six are scaled by the
    same factor so the *direction* of motion is preserved rather than clipped.
    """
    surge, sway, heave, yaw, roll = (_clamp(v) for v in (surge, sway, heave, yaw, roll))
    raw = [
        surge - sway - yaw,   # FL
        surge + sway + yaw,   # FR
        surge + sway - yaw,   # RL
        surge - sway + yaw,   # RR
        heave + roll,         # VL
        heave - roll,         # VR
    ]
    peak = max(abs(v) for v in raw)
    if peak > 1.0:
        raw = [v / peak for v in raw]
    return raw


def to_microseconds(values, polarity=None):
    """Map normalised thrust to ESC pulse widths in microseconds."""
    polarity = polarity or config.POLARITY
    out = []
    for v, p in zip(values, polarity):
        v = v * p
        if abs(v) < config.DEADBAND:
            v = 0.0
        us = config.PWM_NEUTRAL_US + v * config.PWM_RANGE_US
        out.append(int(round(_clamp(us, config.PWM_MIN_US, config.PWM_MAX_US))))
    return out


def neutral():
    return [config.PWM_NEUTRAL_US] * len(config.THRUSTERS)
