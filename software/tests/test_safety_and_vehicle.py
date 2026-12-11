from rov import config, mixer
from rov.bus import SimBus, SimModule
from rov.modules import TYPE_LIGHT, encode_card
from rov.safety import Safety
from rov.vehicle import SimLink, Vehicle


def test_boots_disarmed():
    s = Safety()
    assert s.armed is False and s.reason == "boot"


def test_arm_needs_zero_input():
    s = Safety()
    s.feed(0.0)
    s.request(True, 0.5)
    assert not s.armed and s.reason == "arm_needs_zero_input"
    s.request(True, 0.0)
    assert s.armed


def test_watchdog_disarms_and_stays_disarmed():
    s = Safety()
    s.feed(0.0)
    s.request(True, 0.0)
    assert s.check(0.5) is True
    assert s.check(config.WATCHDOG_S + 0.1) is False and s.reason == "link_lost"
    s.feed(2.0)
    assert s.check(2.0) is False          # link back, but must be re-armed explicitly


def test_leak_latches_and_blocks_arming():
    s = Safety()
    s.feed(0.0)
    s.request(True, 0.0)
    s.set_leak(True)
    assert not s.armed and s.reason == "leak"
    s.set_leak(False)                      # a dry sensor does NOT clear the latch
    s.request(True, 0.0)
    assert not s.armed and s.leak_latched


def make_vehicle():
    bus = SimBus()
    bus.plug(0x20, SimModule(encode_card(TYPE_LIGHT, "LIGHT")))
    link = SimLink()
    return Vehicle(bus, link), link


def test_full_command_to_microseconds():
    v, link = make_vehicle()
    v.handle_command({"arm": True}, 0.0)
    v.handle_command({"arm": True, "surge": 0.5}, 0.05)
    assert v.tick(0.05) == [1700, 1700, 1700, 1700, 1500, 1500]
    assert link.last == [1700, 1700, 1700, 1700, 1500, 1500]


def test_disarmed_vehicle_outputs_neutral():
    v, _ = make_vehicle()
    v.handle_command({"arm": False, "surge": 1.0}, 0.0)
    assert v.tick(0.0) == mixer.neutral()


def test_silence_cuts_thrust():
    v, _ = make_vehicle()
    v.handle_command({"arm": True}, 0.0)
    v.handle_command({"arm": True, "surge": 0.5}, 0.05)
    assert v.tick(0.05)[0] == 1700
    assert v.tick(0.05 + config.WATCHDOG_S + 0.2) == mixer.neutral()


def test_leak_cuts_thrust_immediately():
    v, _ = make_vehicle()
    v.handle_command({"arm": True}, 0.0)
    v.handle_command({"arm": True, "heave": 0.5}, 0.05)
    v.set_leak(True)
    assert v.tick(0.06) == mixer.neutral()
    assert v.telemetry(0.06)["reason"] == "leak"


def test_module_command_and_dropped_report():
    v, _ = make_vehicle()
    v.tick(0.0)  # first tick scans the bus
    v.handle_command({"modules": {"light:0": {"brightness": 100}, "gripper:0": {"angle": 5}}}, 0.1)
    t = v.telemetry(0.1)
    assert t["modules"]["light:0"]["reading"]["brightness"] == 100
    assert t["dropped_commands"] == ["gripper:0"]
