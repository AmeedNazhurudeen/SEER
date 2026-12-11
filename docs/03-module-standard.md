# SEER plug-and-play module standard (v1)

The idea that makes "plug and play" achievable for a student: **a module is a connector plus a 17-byte identity card.**
The main computer scans the bus, reads each identity card, and picks a driver. No payload-specific wiring or
re-flashing of the main computer.

## Connector (one standard 4-pin underwater-rated connector per slot)

| Pin | Signal |
|---|---|
| 1 | +5 V (or battery-derived 5 V rail) |
| 2 | GND |
| 3 | SDA (I²C) |
| 4 | SCL (I²C) |

Heavy loads (lights, gripper) take power from a separate 2-pin connector, never through the signal connector.

## Slots and addresses

Eight slots, I²C addresses `0x20` to `0x27`. The slot is set by 3 address-jumper pads on the module board.
The registry key of a module is `"<type name>:<instance>"`, for example `light:0`.

## Identity card (registers `0x00`-`0x10`, read-only)

| Byte | Field | Notes |
|---|---|---|
| 0-1 | magic | `0x53 0x45` ("SE") |
| 2 | protocol version | currently `1` |
| 3 | type id | see table below |
| 4 | hardware revision | |
| 5 | channels | how many controllable values the module has |
| 6 | instance | which one of several of the same type |
| 7 | reserved | `0` |
| 8-15 | name | ASCII, space-padded, for humans |
| 16 | checksum | XOR of bytes 0-15 |

A card with a wrong magic, an unknown protocol version or a bad checksum is **ignored and reported**, never driven.

## Type ids

| id | Type | Registers (after the card) |
|---|---|---|
| `0x01` | light | `0x20` brightness 0-255 (write) |
| `0x02` | env (depth, temperature) | `0x20-0x21` depth in mm, `0x22-0x23` temperature in 0.01 °C, signed (read, big-endian) |
| `0x03` | gripper | `0x20` angle 0-180 degrees (write) |
| `0x7F` | generic | raw read/write, driver supplied separately |

## Behaviour

- The Pi scans all eight addresses every 2 s. A new valid card means **module added**; a missing one means
  **module removed** (after two missed scans, to avoid flicker).
- A removed actuator module is treated as off. A command to a module that is not present is dropped and reported.
- Adding a new module type = one new row above + one new driver class. The vehicle code does not change.

## Why not CAN, USB or ROS nodes?

For a student in 2023, I²C with a tiny MCU per module is cheap and debuggable with an Arduino and a logic analyser.
CAN or RS-485 would be the upgrade for longer cable runs; the identity card format would stay the same.

---
## v1.1 additions (ROS 2 package)
The AMROV report says the vehicle can "switch between sonar, camera and environmental sensors (temperature, pH, turbidity)". Three types were added; the card format and
all v1 types are **unchanged**, so v1 modules still work.

| id | Type | Commands | Readings |
|---|---|---|---|
| `0x04` | sonar | `ping` (bool) | (range comes from the sonar driver) |
| `0x05` | camera | `tilt_deg` -45..45 | |
| `0x06` | water_quality | none | `ph`, `turbidity_ntu`, `temp_c` |

`gripper` (0x03) is the manipulator arm. Implementation and tests: `ros2_ws/src/seer_robot/seer_robot/payload.py`; a test checks that the v1 card bytes and the mixer
equal the standalone `software/rov` implementation.
