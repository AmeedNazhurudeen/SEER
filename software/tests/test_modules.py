import pytest
from rov import config
from rov.bus import SimBus, SimModule
from rov.modules import (CARD_LEN, CardError, Registry, TYPE_ENV, TYPE_GRIPPER, TYPE_LIGHT,
                         decode_card, encode_card)


def test_card_roundtrip():
    raw = encode_card(TYPE_LIGHT, "LIGHT-A", hw_rev=2, channels=1, instance=3)
    assert len(raw) == CARD_LEN
    c = decode_card(raw)
    assert (c.type_id, c.hw_rev, c.instance, c.name, c.key) == (TYPE_LIGHT, 2, 3, "LIGHT-A", "light:3")


def test_bad_checksum_rejected():
    raw = bytearray(encode_card(TYPE_LIGHT, "X"))
    raw[16] ^= 0xFF
    with pytest.raises(CardError):
        decode_card(bytes(raw))


def test_bad_magic_and_version_rejected():
    raw = bytearray(encode_card(TYPE_LIGHT, "X"))
    raw[0] = 0
    with pytest.raises(CardError):
        decode_card(bytes(raw))
    with pytest.raises(CardError):
        decode_card(encode_card(TYPE_LIGHT, "X", version=9))


def make_bus():
    bus = SimBus()
    bus.plug(0x20, SimModule(encode_card(TYPE_LIGHT, "LIGHT")))
    return bus


def test_scan_finds_module_and_hotplug_add_remove():
    bus = make_bus()
    reg = Registry(bus)
    assert reg.scan() == (["light:0"], [])
    bus.plug(0x23, SimModule(encode_card(TYPE_GRIPPER, "GRIP")))
    assert reg.scan() == (["gripper:0"], [])
    bus.unplug(0x23)
    assert reg.scan() == ([], [])                  # first miss: not removed yet
    assert reg.scan() == ([], ["gripper:0"])       # second miss: removed
    assert "gripper:0" not in reg.snapshot()


def test_bad_card_is_reported_not_driven():
    bus = SimBus()
    bad = bytearray(encode_card(TYPE_LIGHT, "X"))
    bad[16] ^= 1
    bus.plug(0x24, SimModule(bytes(bad)))
    reg = Registry(bus)
    assert reg.scan() == ([], [])
    assert 0x24 in reg.rejected and reg.snapshot() == {}


def test_command_light_and_missing_module_dropped():
    bus = make_bus()
    reg = Registry(bus)
    reg.scan()
    assert reg.command("light:0", {"brightness": 300}) is True      # clamped to 255
    assert reg.snapshot()["light:0"]["reading"]["brightness"] == 255
    assert reg.command("gripper:0", {"angle": 10}) is False


def test_env_reading_decodes_signed_temperature():
    bus = SimBus()
    bus.plug(0x21, SimModule(encode_card(TYPE_ENV, "ENV"),
                             regs={0x20: 0x00, 0x21: 0x64, 0x22: 0xFF, 0x23: 0x38}))  # 0.1 m, -2.00 C
    reg = Registry(bus)
    reg.scan()
    r = reg.snapshot()["env:0"]["reading"]
    assert r["depth_m"] == pytest.approx(0.1) and r["temp_c"] == pytest.approx(-2.0)


def test_sensor_cannot_be_commanded():
    bus = SimBus()
    bus.plug(0x21, SimModule(encode_card(TYPE_ENV, "ENV")))
    reg = Registry(bus)
    reg.scan()
    assert reg.command("env:0", {"x": 1}) is False
