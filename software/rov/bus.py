"""I2C bus access: a real one (smbus2, imported lazily) and a simulated one for laptops and tests."""


class BusError(Exception):
    pass


class SimModule:
    """A fake plug-in module: an identity card plus a small register file."""

    def __init__(self, card: bytes, regs=None):
        self.card = bytes(card)
        self.regs = dict(regs or {})

    def read(self, reg, n):
        data = bytearray()
        for i in range(n):
            r = reg + i
            if r < len(self.card):
                data.append(self.card[r])
            else:
                data.append(self.regs.get(r, 0))
        return bytes(data)

    def write(self, reg, data):
        for i, b in enumerate(data):
            self.regs[reg + i] = b


class SimBus:
    def __init__(self):
        self._mods = {}

    def plug(self, addr, module: SimModule):
        self._mods[addr] = module

    def unplug(self, addr):
        self._mods.pop(addr, None)

    def read(self, addr, reg, n):
        if addr not in self._mods:
            raise BusError(f"no device at 0x{addr:02x}")
        return self._mods[addr].read(reg, n)

    def write(self, addr, reg, data):
        if addr not in self._mods:
            raise BusError(f"no device at 0x{addr:02x}")
        self._mods[addr].write(reg, bytes(data))


class SmbusBus:  # pragma: no cover - needs real hardware
    def __init__(self, bus_number=1):
        from smbus2 import SMBus
        self._bus = SMBus(bus_number)

    def read(self, addr, reg, n):
        try:
            return bytes(self._bus.read_i2c_block_data(addr, reg, n))
        except OSError as e:
            raise BusError(str(e)) from e

    def write(self, addr, reg, data):
        try:
            self._bus.write_i2c_block_data(addr, reg, list(data))
        except OSError as e:
            raise BusError(str(e)) from e
