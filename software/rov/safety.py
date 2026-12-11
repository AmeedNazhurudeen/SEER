"""Arm / watchdog / leak logic. Pure and clock-injected so it is easy to test."""
from . import config


class Safety:
    def __init__(self):
        self.armed = False
        self.reason = "boot"
        self.leak_latched = False
        self._last_cmd = None

    def feed(self, now):
        self._last_cmd = now

    def link_age(self, now):
        return None if self._last_cmd is None else now - self._last_cmd

    def set_leak(self, leak: bool):
        if leak:
            self.leak_latched = True
            self.armed = False
            self.reason = "leak"

    def request(self, arm: bool, axes_peak: float):
        """Handle the operator's arm flag from a command packet."""
        if not arm:
            if self.armed:
                self.reason = "disarmed_by_operator"
            self.armed = False
            return
        if self.armed:
            return
        if self.leak_latched:
            self.reason = "leak"
        elif axes_peak > config.ARM_INPUT_LIMIT:
            self.reason = "arm_needs_zero_input"
        else:
            self.armed = True
            self.reason = "ok"

    def check(self, now):
        """Call every tick. Disarms if the link is silent."""
        age = self.link_age(now)
        if self.armed and (age is None or age > config.WATCHDOG_S):
            self.armed = False
            self.reason = "link_lost"
        return self.armed
