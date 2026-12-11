"""Node 302 logic: choose between operator (manual) and autonomy commands. Manual override always wins."""
AXES = ("surge", "sway", "heave", "yaw", "roll")
OVERRIDE_PEAK = 0.05
FRESH_S = 0.5
ZERO = dict.fromkeys(AXES, 0.0)


def peak(cmd):
    return max(abs(cmd[a]) for a in AXES)


def arbitrate(manual, auto, manual_age, auto_age, auto_enabled):
    """manual/auto: dict of axes or None. ages in seconds or None. Returns (cmd, source)."""
    if manual is not None and manual_age is not None and manual_age < FRESH_S and peak(manual) > OVERRIDE_PEAK:
        return manual, "manual"
    if auto_enabled and auto is not None and auto_age is not None and auto_age < FRESH_S:
        return auto, "auto"
    return dict(ZERO), "none"
