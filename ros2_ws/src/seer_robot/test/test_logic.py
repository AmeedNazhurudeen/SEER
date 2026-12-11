import math, random, sys
from pathlib import Path
import pytest
from seer_robot import mixer, payload, autopilot, safety, arbiter
from seer_robot.dynamics import VehicleSim, wrap
from seer_robot.autopilot import Autopilot, speed_limit


# ---------------- mixer parity with the standalone SEER-ROV/software implementation ----------------
SOFT = Path(__file__).resolve().parents[4] / "software"


def test_mixer_matches_standalone_software():
    sys.path.insert(0, str(SOFT))
    from rov import mixer as ref
    random.seed(3)
    for _ in range(200):
        a = [random.uniform(-1.2, 1.2) for _ in range(5)]
        assert mixer.mix(*a) == pytest.approx(ref.mix(*a))
        assert mixer.to_microseconds(mixer.mix(*a)) == ref.to_microseconds(ref.mix(*a))


def test_card_format_matches_standalone_software_for_v1_types():
    sys.path.insert(0, str(SOFT))
    from rov import modules as ref
    for t in (payload.LIGHT, payload.ENV, payload.GRIPPER):
        assert payload.encode_card(t, "ABC", instance=2) == ref.encode_card(t, "ABC", instance=2)


# ---------------- payload standard v1.1 ----------------
def test_all_module_types_roundtrip():
    for tid in payload.TYPE_NAMES:
        c = payload.decode_card(payload.encode_card(tid, "X", instance=3))
        assert c["type_id"] == tid and c["instance"] == 3 and c["key"] == f"{payload.TYPE_NAMES[tid]}:3"


def test_bad_cards_rejected():
    raw = bytearray(payload.encode_card(payload.LIGHT, "L")); raw[16] ^= 1
    for bad in (bytes(raw), payload.encode_card(payload.LIGHT, "L", version=7), payload.encode_card(0x55, "L"), b"short"):
        with pytest.raises(payload.CardError):
            payload.decode_card(bad)


def test_hotplug_six_module_types_and_slot_rules():
    bus = payload.SlotBus(); reg = payload.Registry(bus)
    for slot, t in enumerate([payload.LIGHT, payload.ENV, payload.GRIPPER, payload.SONAR, payload.CAMERA, payload.WATER_QUALITY]):
        bus.plug(slot, t, "M")
    added, removed = reg.scan()
    assert sorted(added) == sorted(["light:0", "env:0", "gripper:0", "sonar:0", "camera:0", "water_quality:0"]) and removed == []
    with pytest.raises(ValueError): bus.plug(0, payload.LIGHT, "X")      # occupied
    with pytest.raises(ValueError): bus.plug(8, payload.LIGHT, "X")      # out of range
    bus.unplug(3)
    assert reg.scan() == ([], []) and reg.scan() == ([], ["sonar:0"])    # two missed scans before removal
    with pytest.raises(ValueError): bus.unplug(3)


def test_bad_card_reported_not_added():
    bus = payload.SlotBus(); reg = payload.Registry(bus)
    bad = bytearray(payload.encode_card(payload.LIGHT, "L")); bad[16] ^= 1
    bus.plug(2, payload.LIGHT, card=bytes(bad))
    assert reg.scan() == ([], []) and 2 in reg.rejected


def test_module_commands_and_clamping():
    bus = payload.SlotBus(); reg = payload.Registry(bus)
    for slot, t in enumerate([payload.LIGHT, payload.GRIPPER, payload.CAMERA, payload.SONAR, payload.ENV]): bus.plug(slot, t, "M")
    reg.scan()
    assert reg.command("light:0", {"brightness": 999}) and bus.regs(0)["brightness"] == 255
    assert reg.command("gripper:0", {"angle": -5}) and bus.regs(1)["angle"] == 0
    assert reg.command("camera:0", {"tilt_deg": 90}) and bus.regs(2)["tilt_deg"] == 45
    assert reg.command("sonar:0", {"ping": False}) and bus.regs(3)["ping"] is False
    assert reg.command("env:0", {"x": 1}) is False and reg.command("water_quality:0", {}) is False


def test_sensor_modules_report_readings():
    bus = payload.SlotBus(); reg = payload.Registry(bus); bus.plug(0, payload.ENV, "E"); bus.plug(1, payload.WATER_QUALITY, "W"); reg.scan()
    reg.set_environment(2.5, 28.4, 8.1, 1.3)
    assert '"depth_m": 2.5' in reg.reading_json("env:0") and '"ph": 8.1' in reg.reading_json("water_quality:0")


def test_pulled_module_before_scan_does_not_crash():
    bus = payload.SlotBus(); reg = payload.Registry(bus); bus.plug(3, payload.SONAR, "S"); reg.scan(); bus.unplug(3)
    assert reg.reading_json("sonar:0") == "{}" and reg.command("sonar:0", {}) is False
    reg.set_environment(1, 20, 8, 1)


# ---------------- numpy uint16 regression (ROS delivers thruster arrays as numpy uint16) ----------------
def test_numpy_uint16_microseconds_do_not_wrap():
    import numpy as np
    assert mixer.from_microseconds(np.array([1300, 1700, 1500, 1100, 1900, 1500], dtype=np.uint16)) == pytest.approx([-0.5, 0.5, 0, -1, 1, 0])


# ---------------- autopilot ----------------
def test_speed_limit_curve():
    assert speed_limit(None) == 1.0 and speed_limit(0.5) == 0.0 and speed_limit(2.0) == 1.0 and 0 < speed_limit(1.1) < 1


def run(ap, sim, seconds, rng_fn=None, dt=0.02):
    for _ in range(int(seconds / dt)):
        cmd, info = ap.update(sim.yaw, sim.depth, sim.sonar() if rng_fn is None else rng_fn(sim), dt)
        sim.step(mixer.from_microseconds(mixer.to_microseconds(mixer.mix(**cmd))), dt)
    return info


def test_depth_and_heading_hold_recover_from_disturbance():
    sim = VehicleSim(pool=(50, 50), seabed=20); sim.z = -1.5; ap = Autopilot(); ap.engage_hold(sim.yaw, sim.depth)
    sim.yaw += math.radians(40); sim.z -= 0.8                           # kick: turned 40 deg and 0.8 m too deep
    run(ap, sim, 12)
    assert abs(sim.depth - 1.5) < 0.1 and abs(wrap(sim.yaw)) < math.radians(3)


def test_mission_legs_complete_with_correct_headings_and_depth():
    sim = VehicleSim(pool=(80, 80), seabed=20); ap = Autopilot(legs=[(0, 2.0, 5, 0.5), (90, 2.0, 5, 0.5)]); ap.start_mission()
    info = run(ap, sim, 40)
    assert info["mode"] == "done"
    assert sim.x > 1.0 and sim.y > 1.0                                  # first leg east (+x), second leg north (+y)
    assert abs(sim.depth - 2.0) < 0.3 and abs(wrap(sim.yaw - math.pi / 2)) < math.radians(10)


def test_obstacle_blocks_mission_and_pauses_leg_clock():
    sim = VehicleSim(pool=(6, 5), seabed=20); sim.z = -1.0; ap = Autopilot(legs=[(0, 1.0, 120, 0.6)]); ap.start_mission()
    smallest = 99.0
    for _ in range(int(60 / 0.02)):
        cmd, info = ap.update(sim.yaw, sim.depth, sim.sonar(), 0.02)
        sim.step(mixer.from_microseconds(mixer.to_microseconds(mixer.mix(**cmd))), 0.02); smallest = min(smallest, sim.sonar())
    assert info["blocked"] and info["mode"] == "mission" and info["leg"] == 0
    assert smallest > 0.25                                              # stopped short of the wall (sonar sees the wall at 6 m)
    assert ap.leg_t < 60                                                # clock paused while blocked (would be 60 s if it kept running)


# ---------------- safety + arbiter (carried over, same rules) ----------------
def test_safety_and_arbiter_rules():
    s = safety.Safety(); assert not s.armed
    assert s.request_arm(True, 0.0)[0] is False                         # no link yet
    s.feed(0.0, 0.5); assert s.request_arm(True, 0.1)[1] == "refused: inputs not at zero"
    s.feed(0.2, 0.0); assert s.request_arm(True, 0.2) == (True, "armed")
    assert s.tick(safety.WATCHDOG_S + 0.5) is False and s.reason == "link_lost"
    s.feed(9, 0.0); s.request_arm(True, 9); s.set_leak(True); assert not s.armed and s.request_arm(True, 9.1)[0] is False
    z = arbiter.ZERO; m = dict(z, surge=0.3); a = dict(z, surge=0.6)
    assert arbiter.arbitrate(m, a, 0.1, 0.1, True)[1] == "manual" and arbiter.arbitrate(dict(z), a, 0.1, 0.1, True)[1] == "auto"
    assert arbiter.arbitrate(None, a, None, 0.1, False)[1] == "none"
