"""SEER plug-and-play payload standard v1.1 (docs/03-module-standard.md).
v1 types (light, env, gripper) are unchanged. v1.1 adds the modules named in the AMROV progress report ("switch between sonar, camera
and environmental sensors (temperature, pH, turbidity)"): sonar, camera, water_quality. Same 17-byte identity card, 8 slots (I2C 0x20-0x27 on
the real vehicle; a simulated slot bus here)."""
import json

MAGIC = b"SE"
CARD_LEN = 17
PROTOCOL = 1
LIGHT, ENV, GRIPPER, SONAR, CAMERA, WATER_QUALITY, GENERIC = 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x7F
TYPE_NAMES = {LIGHT: "light", ENV: "env", GRIPPER: "gripper", SONAR: "sonar", CAMERA: "camera", WATER_QUALITY: "water_quality", GENERIC: "generic"}
NAME_TO_TYPE = {v: k for k, v in TYPE_NAMES.items()}
N_SLOTS, MISSES_TO_REMOVE = 8, 2


class CardError(Exception):
    pass


def encode_card(type_id, name="", hw_rev=1, channels=1, instance=0, version=PROTOCOL):
    body = bytearray(MAGIC) + bytes([version, type_id, hw_rev, channels, instance, 0]) + name.encode("ascii", "replace")[:8].ljust(8, b" ")
    x = 0
    for b in body:
        x ^= b
    return bytes(body + bytes([x]))


def decode_card(raw):
    if len(raw) != CARD_LEN: raise CardError("wrong length")
    if raw[:2] != MAGIC: raise CardError("bad magic")
    x = 0
    for b in raw[:16]:
        x ^= b
    if x != raw[16]: raise CardError("bad checksum")
    if raw[2] != PROTOCOL: raise CardError(f"unsupported protocol version {raw[2]}")
    if raw[3] not in TYPE_NAMES: raise CardError(f"unknown type 0x{raw[3]:02x}")
    return {"type_id": raw[3], "hw_rev": raw[4], "channels": raw[5], "instance": raw[6],
            "name": raw[8:16].decode("ascii", "replace").strip(), "key": f"{TYPE_NAMES[raw[3]]}:{raw[6]}"}


class SlotBus:
    """Eight payload slots. A slot is empty (None) or holds {card, regs}."""

    def __init__(self):
        self.slots = [None] * N_SLOTS

    def plug(self, slot, type_id, name="", instance=0, card=None):
        if not 0 <= slot < N_SLOTS: raise ValueError(f"slot {slot} out of range (0-{N_SLOTS - 1})")
        if self.slots[slot] is not None: raise ValueError(f"slot {slot} already occupied")
        self.slots[slot] = {"card": card or encode_card(type_id, name, instance=instance), "regs": {}}

    def unplug(self, slot):
        if not 0 <= slot < N_SLOTS or self.slots[slot] is None: raise ValueError(f"slot {slot} is empty")
        self.slots[slot] = None

    def read_card(self, slot):
        return None if self.slots[slot] is None else self.slots[slot]["card"]

    def regs(self, slot):
        return {} if self.slots[slot] is None else self.slots[slot]["regs"]


class Registry:
    """Scans the slots, tracks which modules are present (hot-plug), and routes commands."""

    def __init__(self, bus):
        self.bus, self.mods, self.rejected, self._misses = bus, {}, {}, {}

    def scan(self):
        added, removed, by_slot = [], [], {m["slot"]: k for k, m in self.mods.items()}
        for slot in range(N_SLOTS):
            raw = self.bus.read_card(slot)
            if raw is None:
                if slot in by_slot:
                    self._misses[slot] = self._misses.get(slot, 0) + 1
                    if self._misses[slot] >= MISSES_TO_REMOVE:
                        removed.append(by_slot[slot]); del self.mods[by_slot[slot]]; self._misses.pop(slot)
                self.rejected.pop(slot, None)
                continue
            self._misses.pop(slot, None)
            try:
                card = decode_card(raw)
            except CardError as e:
                self.rejected[slot] = str(e); continue
            self.rejected.pop(slot, None)
            if card["key"] not in self.mods:
                self.mods[card["key"]] = {"slot": slot, **card}; added.append(card["key"])
        return added, removed

    def command(self, key, params):
        """True if delivered. Sensors, absent and half-pulled modules drop the command."""
        m = self.mods.get(key)
        if m is None or self.bus.read_card(m["slot"]) is None: return False
        r, t = self.bus.regs(m["slot"]), m["type_id"]
        if t == LIGHT: r["brightness"] = int(max(0, min(255, params.get("brightness", 0))))
        elif t == GRIPPER: r["angle"] = int(max(0, min(180, params.get("angle", 90))))
        elif t == SONAR: r["ping"] = bool(params.get("ping", True))
        elif t == CAMERA: r["tilt_deg"] = int(max(-45, min(45, params.get("tilt_deg", 0))))
        else: return False
        return True

    def set_environment(self, depth_m, temp_c, ph, turbidity_ntu):
        """Feed the sensor modules (simulation: values come from the sim; real vehicle: the module's own sensor)."""
        for m in self.mods.values():
            r = self.bus.regs(m["slot"])
            if m["type_id"] == ENV: r["depth_m"], r["temp_c"] = round(depth_m, 3), round(temp_c, 2)
            elif m["type_id"] == WATER_QUALITY: r["ph"], r["turbidity_ntu"], r["temp_c"] = round(ph, 2), round(turbidity_ntu, 2), round(temp_c, 2)

    def reading_json(self, key):
        return json.dumps(self.bus.regs(self.mods[key]["slot"]), sort_keys=True)
