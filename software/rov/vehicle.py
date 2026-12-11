"""The onboard brain: command in, thruster microseconds and telemetry out. No sockets here, so it is testable."""
from . import config, mixer
from .modules import Registry
from .safety import Safety

AXES = ("surge", "sway", "heave", "yaw", "roll")


class SimLink:
    """Stands in for the serial link to the thruster Arduino."""

    def __init__(self):
        self.last = mixer.neutral()

    def send(self, microseconds):
        self.last = list(microseconds)


class SerialLink:  # pragma: no cover - needs real hardware
    def __init__(self, port, baud=115200):
        import serial
        self._ser = serial.Serial(port, baud, timeout=0)

    def send(self, microseconds):
        self._ser.write(("T," + ",".join(str(u) for u in microseconds) + "\n").encode())


class Vehicle:
    def __init__(self, bus, link):
        self.safety = Safety()
        self.registry = Registry(bus)
        self.link = link
        self.axes = dict.fromkeys(AXES, 0.0)
        self.dropped = []
        self._next_scan = 0.0

    def handle_command(self, cmd: dict, now: float):
        self.safety.feed(now)
        self.axes = {a: float(cmd.get(a, 0.0)) for a in AXES}
        peak = max(abs(v) for v in self.axes.values())
        self.safety.request(bool(cmd.get("arm", False)), peak)
        self.dropped = []
        for key, params in (cmd.get("modules") or {}).items():
            if not self.registry.command(key, params):
                self.dropped.append(key)

    def set_leak(self, leak: bool):
        self.safety.set_leak(leak)

    def tick(self, now: float):
        if now >= self._next_scan:
            self.registry.scan()
            self._next_scan = now + config.MODULE_SCAN_PERIOD_S
        if self.safety.check(now):
            us = mixer.to_microseconds(mixer.mix(**self.axes))
        else:
            us = mixer.neutral()
        self.link.send(us)
        return us

    def telemetry(self, now: float):
        age = self.safety.link_age(now)
        return {
            "armed": self.safety.armed,
            "reason": self.safety.reason,
            "leak": self.safety.leak_latched,
            "link_age": None if age is None else round(age, 2),
            "thrusters": dict(zip(config.THRUSTERS, self.link.last)),
            "modules": self.registry.snapshot(),
            "rejected_modules": dict(self.registry.rejected),
            "dropped_commands": list(self.dropped),
        }
