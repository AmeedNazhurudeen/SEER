"""Plug-and-play module standard v1: identity card, drivers, hot-plug registry. See docs/03."""
from dataclasses import dataclass
from . import config
from .bus import BusError

MAGIC = b"SE"
PROTOCOL_VERSION = 1
CARD_LEN = 17

TYPE_LIGHT, TYPE_ENV, TYPE_GRIPPER, TYPE_GENERIC = 0x01, 0x02, 0x03, 0x7F
TYPE_NAMES = {TYPE_LIGHT: "light", TYPE_ENV: "env", TYPE_GRIPPER: "gripper", TYPE_GENERIC: "generic"}


class CardError(Exception):
    pass


@dataclass(frozen=True)
class Card:
    type_id: int
    hw_rev: int
    channels: int
    instance: int
    name: str

    @property
    def key(self):
        return f"{TYPE_NAMES.get(self.type_id, 'unknown')}:{self.instance}"


def encode_card(type_id, name="", hw_rev=1, channels=1, instance=0, version=PROTOCOL_VERSION) -> bytes:
    body = bytearray(MAGIC)
    body += bytes([version, type_id, hw_rev, channels, instance, 0])
    body += name.encode("ascii", "replace")[:8].ljust(8, b" ")
    checksum = 0
    for b in body:
        checksum ^= b
    body.append(checksum)
    return bytes(body)


def decode_card(raw: bytes) -> Card:
    if len(raw) != CARD_LEN:
        raise CardError("card has wrong length")
    if raw[:2] != MAGIC:
        raise CardError("bad magic")
    checksum = 0
    for b in raw[:16]:
        checksum ^= b
    if checksum != raw[16]:
        raise CardError("bad checksum")
    if raw[2] != PROTOCOL_VERSION:
        raise CardError(f"unsupported protocol version {raw[2]}")
    if raw[3] not in TYPE_NAMES:
        raise CardError(f"unknown type id 0x{raw[3]:02x}")
    return Card(type_id=raw[3], hw_rev=raw[4], channels=raw[5], instance=raw[6],
                name=raw[8:16].decode("ascii", "replace").strip())


# ---- drivers: turn a command dict into register writes, and registers into readings ----

class Driver:
    def __init__(self, bus, addr):
        self.bus, self.addr = bus, addr

    def command(self, params):  # actuators override
        raise BusError("module cannot be commanded")

    def read(self):
        return {}


class LightDriver(Driver):
    def command(self, params):
        level = int(max(0, min(255, params.get("brightness", 0))))
        self.bus.write(self.addr, 0x20, [level])

    def read(self):
        return {"brightness": self.bus.read(self.addr, 0x20, 1)[0]}


class GripperDriver(Driver):
    def command(self, params):
        angle = int(max(0, min(180, params.get("angle", 90))))
        self.bus.write(self.addr, 0x20, [angle])

    def read(self):
        return {"angle": self.bus.read(self.addr, 0x20, 1)[0]}


class EnvDriver(Driver):
    def read(self):
        raw = self.bus.read(self.addr, 0x20, 4)
        depth_mm = (raw[0] << 8) | raw[1]
        temp = (raw[2] << 8) | raw[3]
        if temp >= 0x8000:
            temp -= 0x10000
        return {"depth_m": depth_mm / 1000.0, "temp_c": temp / 100.0}


DRIVERS = {TYPE_LIGHT: LightDriver, TYPE_ENV: EnvDriver, TYPE_GRIPPER: GripperDriver, TYPE_GENERIC: Driver}


class Registry:
    """Scans the bus, keeps track of which modules are present, and routes commands."""

    def __init__(self, bus):
        self.bus = bus
        self._mods = {}     # key -> (addr, card, driver)
        self._misses = {}   # addr -> consecutive missed scans
        self.rejected = {}  # addr -> reason (bad card seen at that address)

    def scan(self):
        """Scan all slots. Returns (added_keys, removed_keys)."""
        added, removed = [], []
        by_addr = {addr: key for key, (addr, _, _) in self._mods.items()}
        for addr in range(config.I2C_FIRST_ADDR, config.I2C_LAST_ADDR + 1):
            try:
                raw = self.bus.read(addr, 0x00, CARD_LEN)
            except BusError:
                if addr in by_addr:
                    self._misses[addr] = self._misses.get(addr, 0) + 1
                    if self._misses[addr] >= config.MODULE_MISSES_TO_REMOVE:
                        key = by_addr[addr]
                        del self._mods[key]
                        self._misses.pop(addr, None)
                        removed.append(key)
                self.rejected.pop(addr, None)
                continue
            self._misses.pop(addr, None)
            try:
                card = decode_card(raw)
            except CardError as e:
                self.rejected[addr] = str(e)
                continue
            self.rejected.pop(addr, None)
            if card.key not in self._mods:
                self._mods[card.key] = (addr, card, DRIVERS[card.type_id](self.bus, addr))
                added.append(card.key)
        return added, removed

    def command(self, key, params):
        """Returns True if delivered, False if dropped (module missing or not commandable)."""
        if key not in self._mods:
            return False
        try:
            self._mods[key][2].command(params)
            return True
        except BusError:
            return False

    def snapshot(self):
        out = {}
        for key, (addr, card, driver) in self._mods.items():
            try:
                reading = driver.read()
            except BusError:
                reading = {}
            out[key] = {"addr": addr, "name": card.name, "hw_rev": card.hw_rev, "reading": reading}
        return out
