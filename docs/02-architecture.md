# Architecture

```
 TOPSIDE LAPTOP                        TETHER (Ethernet)            ROV (inside sealed tube)
┌────────────────────┐   UDP 5005 cmd  ┌───────────┐   ┌───────────────────────────────────────────┐
│ Flask page         │ ───────────────▶│           │──▶│ Raspberry Pi: software/rov                 │
│ keyboard / gamepad │ ◀─────────────── │           │   │  • safety (arm, watchdog, leak)            │
│ module list        │   UDP 5006 telem└───────────┘   │  • mixer (surge/sway/heave/yaw/roll → 6)   │
└────────────────────┘                                  │  • module registry (scan, hot-plug)        │
                                                        └──────┬───────────────────────┬────────────┘
                                                      serial   │                       │ I²C slots 0x20-0x27
                                                               ▼                       ▼
                                                  ┌───────────────────────┐   ┌──────────────────────┐
                                                  │ Arduino: 6 ESC + leak │   │ plug-in modules      │
                                                  │ failsafe if silent    │   │ light, env, gripper… │
                                                  └───────────────────────┘   └──────────────────────┘
```

## Why this split

- **Arduino does only the hard-real-time, safety-critical bit:** generate six ESC pulses and cut them if the Pi goes
  quiet or the leak pin fires. It cannot be crashed by a Python exception.
- **Pi does thinking:** mixing, module discovery, networking. All of it runs in simulation on a laptop.
- **Topside is a thin client:** it sends *intent* (`surge=0.4`), never PWM values.

## Commands and telemetry (JSON over UDP)

Topside → ROV (target 20 Hz):
```json
{"seq": 17, "arm": true, "surge": 0.3, "sway": 0.0, "heave": 0.0, "yaw": -0.2, "roll": 0.0,
 "modules": {"light:0": {"brightness": 128}}}
```
ROV → topside (5 Hz): `armed`, `reason` (why disarmed), `thrusters` (µs), `modules` (what is plugged in), `leak`, `link_age`.

## Safety rules (all tested)

1. Boots **disarmed**. Arming needs an explicit `arm: true` with all axes near zero.
2. **No command for 1.0 s → thrust zero and disarm** (watchdog).
3. **Leak input → thrust zero and disarm, latched** until the vehicle is power-cycled.
4. Thrust output is clamped to 1100-1900 µs, and the mixer scales rather than clips so directions stay correct.
5. The Arduino repeats rule 2 on its own with a 500 ms silence timeout.

## Axis conventions (so signs are never guessed)

x forward, y left, z up. `surge` + = forward, `sway` + = left, `heave` + = up, `yaw` + = counter-clockwise seen from
above, `roll` + = left side up. Horizontal thrusters sit at the four corners with axes at 45° (an "X"). Check the
polarity of each real thruster on the bench with `config.POLARITY` before it goes in water.
