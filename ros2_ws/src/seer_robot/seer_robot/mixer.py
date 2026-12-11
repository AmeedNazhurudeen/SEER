"""Six-thruster mixer (same maths as SEER-ROV/software/rov/mixer.py).
Frame: x forward, y left, z up. surge+ fwd, sway+ left, heave+ up, yaw+ CCW from above, roll+ left side up.
Order: FL, FR, RL, RR (horizontal, 45 deg X), VL, VR (vertical)."""
THRUSTERS = ("FL", "FR", "RL", "RR", "VL", "VR")
PWM_NEUTRAL, PWM_RANGE, PWM_MIN, PWM_MAX, DEADBAND = 1500, 400, 1100, 1900, 0.03


def _clamp(x, lo=-1.0, hi=1.0):
    return max(lo, min(hi, x))


def mix(surge=0.0, sway=0.0, heave=0.0, yaw=0.0, roll=0.0):
    surge, sway, heave, yaw, roll = (_clamp(v) for v in (surge, sway, heave, yaw, roll))
    raw = [surge - sway - yaw, surge + sway + yaw, surge + sway - yaw, surge - sway + yaw, heave + roll, heave - roll]
    peak = max(abs(v) for v in raw)
    return [v / peak for v in raw] if peak > 1.0 else raw


def to_microseconds(values, polarity=(1,) * 6):
    out = []
    for v, p in zip(values, polarity):
        v *= p
        if abs(v) < DEADBAND:
            v = 0.0
        out.append(int(round(_clamp(PWM_NEUTRAL + v * PWM_RANGE, PWM_MIN, PWM_MAX))))
    return out


def neutral():
    return [PWM_NEUTRAL] * 6


def from_microseconds(us):
    # ROS delivers uint16 arrays as numpy uint16: convert to int first, or 1300 - 1500 wraps to 65336
    return [(int(u) - PWM_NEUTRAL) / PWM_RANGE for u in us]
