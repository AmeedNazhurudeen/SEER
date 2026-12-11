"""Run the onboard loop. `python3 -m rov.main --sim` needs no hardware."""
import argparse
import json
import socket
import time

from . import config
from .bus import SimBus, SimModule, SmbusBus
from .modules import (TYPE_ENV, TYPE_GRIPPER, TYPE_LIGHT, encode_card)
from .vehicle import SerialLink, SimLink, Vehicle


def build_sim_bus():
    bus = SimBus()
    bus.plug(0x20, SimModule(encode_card(TYPE_LIGHT, "LIGHT-A")))
    bus.plug(0x21, SimModule(encode_card(TYPE_ENV, "ENV-A", channels=2),
                             regs={0x20: 0x00, 0x21: 0x64, 0x22: 0x07, 0x23: 0xD0}))  # 0.1 m, 20.00 C
    bus.plug(0x22, SimModule(encode_card(TYPE_GRIPPER, "GRIP-A")))
    return bus


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sim", action="store_true", help="simulated bus and thruster link")
    ap.add_argument("--serial", default="/dev/ttyUSB0", help="thruster Arduino port")
    ap.add_argument("--cmd-port", type=int, default=config.CMD_PORT)
    ap.add_argument("--telem-port", type=int, default=config.TELEM_PORT)
    args = ap.parse_args()

    veh = Vehicle(build_sim_bus(), SimLink()) if args.sim else Vehicle(SmbusBus(), SerialLink(args.serial))
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", args.cmd_port))
    sock.setblocking(False)
    peer, next_telem = None, 0.0
    print(f"SEER ROV onboard loop ({'simulation' if args.sim else 'hardware'}), commands on UDP {args.cmd_port}")
    while True:
        now = time.monotonic()
        try:
            while True:
                data, addr = sock.recvfrom(4096)
                peer = addr[0]
                try:
                    veh.handle_command(json.loads(data), now)
                except (ValueError, TypeError):
                    pass  # ignore malformed packets
        except BlockingIOError:
            pass
        veh.tick(now)
        if peer and now >= next_telem:
            sock.sendto(json.dumps(veh.telemetry(now)).encode(), (peer, args.telem_port))
            next_telem = now + 0.2
        time.sleep(0.02)


if __name__ == "__main__":
    main()
