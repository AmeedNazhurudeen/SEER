"""Node 101 safety logic (simulated Pixhawk): boots disarmed, arm needs ~zero input, link watchdog, latched leak."""
ARM_INPUT_LIMIT = 0.05
WATCHDOG_S = 1.0


class Safety:
    def __init__(self):
        self.armed, self.reason, self.leak = False, "boot", False
        self.last_cmd = None
        self.last_peak = 1.0

    def feed(self, now, axes_peak):
        self.last_cmd, self.last_peak = now, axes_peak

    def link_age(self, now):
        return None if self.last_cmd is None else now - self.last_cmd

    def set_leak(self, leak):
        if leak:
            self.leak, self.armed, self.reason = True, False, "leak"

    def request_arm(self, arm, now):
        """Returns (success, message)."""
        if not arm:
            self.armed, self.reason = False, "disarmed_by_operator"
            return True, "disarmed"
        if self.leak:
            return False, "refused: leak latched"
        age = self.link_age(now)
        if age is None or age > WATCHDOG_S:
            return False, "refused: no command link"
        if self.last_peak > ARM_INPUT_LIMIT:
            return False, "refused: inputs not at zero"
        self.armed, self.reason = True, "ok"
        return True, "armed"

    def tick(self, now):
        age = self.link_age(now)
        if self.armed and (age is None or age > WATCHDOG_S):
            self.armed, self.reason = False, "link_lost"
        return self.armed
