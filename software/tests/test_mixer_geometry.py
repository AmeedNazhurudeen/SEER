"""Independent physics check: compute net force and torque from thruster geometry, not from the mixer's own signs."""
import math
import pytest
from rov import mixer

A, B = 0.2, 0.15                       # thruster offsets from centre, metres (x forward, y left)
S = 1 / math.sqrt(2)
# (position, unit thrust axis) for FL, FR, RL, RR. Axes at 45 deg in an "X".
HORIZ = [((A, B), (S, -S)), ((A, -B), (S, S)), ((-A, B), (S, S)), ((-A, -B), (S, -S))]


def net(values):
    fx = sum(v * d[0] for v, (_, d) in zip(values, HORIZ))
    fy = sum(v * d[1] for v, (_, d) in zip(values, HORIZ))
    tz = sum(v * (p[0] * d[1] - p[1] * d[0]) for v, (p, d) in zip(values, HORIZ))   # CCW positive
    return fx, fy, tz


def test_surge_is_pure_forward_force():
    fx, fy, tz = net(mixer.mix(surge=0.5)[:4])
    assert fx > 0 and fy == pytest.approx(0) and tz == pytest.approx(0)


def test_sway_left_is_pure_leftward_force():
    fx, fy, tz = net(mixer.mix(sway=0.5)[:4])
    assert fy > 0 and fx == pytest.approx(0) and tz == pytest.approx(0)


def test_yaw_ccw_is_pure_ccw_torque():
    fx, fy, tz = net(mixer.mix(yaw=0.5)[:4])
    assert tz > 0 and fx == pytest.approx(0) and fy == pytest.approx(0)
