# Phases and tests, Oct 2022 → Oct 2023

Dates in **bold** are the author's recollection. Everything else is a *plan*, not a record of what happened.

| Phase | Window | Goal | Exit test |
|---|---|---|---|
| 0. Learn | **Oct 2022** (start) | Buoyancy, trim, ESCs, I²C, waterproofing basics | Can explain and demonstrate a floating, level mock-up |
| 1. Frame and tube | Oct to Dec 2022 | Frame with six thruster mounts, sealed electronics tube, leak sensor | Dry tube survives a 30-minute submerged test, leak alarm fires on a wet sensor |
| 2. Move on the bench | Dec 2022 to Jan 2023 | Six thrusters respond to commands, failsafe works | Thrusters spin the right direction; pulling the cable stops them in under 1 s |
| 3. Plug-and-play | Jan to **Feb 2023** | Light, env sensor and gripper modules auto-detected | Hot-plug a module, see it in telemetry within 4 s, unplug and see it vanish |
| 4. Tank and pool | Mar to Jul 2023 | Hold level, drive in all axes, run the tether | 10-minute pool run, no leak, logged video |
| 5. Autonomy concept | **Aug 2023** | Write down the DVL, sonar and SLAM concept | Concept document only. *Not built* |
| 6. Hackathon demo | late 2023 | Working prototype, in-house thrusters | Live demo (5G hackathon) |

## Software tests that exist today (`software/tests`, run with `python3 -m pytest -q tests`)

- Mixer: pure surge, sway, heave, yaw, roll, saturation scaling, polarity flip, µs mapping, plus an independent geometry check of net force and torque.
- Modules: card encode/decode, bad checksum and bad magic rejected, scan finds modules, hot-plug add and remove,
  commands to missing modules dropped, env decoding.
- Safety: boots disarmed, arm needs zero inputs, watchdog timeout, leak latch.
- Integration: a full command packet through the onboard class produces the right thruster microseconds.

## Bench tests still to do on real hardware

1. Compile and flash both Arduino sketches, and check that ESC calibration matches 1100-1900 µs.
2. Run each thruster with the propeller **off** and verify polarity, then fix `POLARITY` in `rov/config.py`.
3. Measure the real watchdog latency with a scope or logic analyser.
4. Check I²C cable length limits at the real tether and connector.
5. Leak sensor wet/dry thresholds.

## Not built (honest list)

Camera streaming, depth hold, heading hold, sonar, DVL, SLAM, any autonomy. The Aug 2023 concept stays a concept until
the vehicle can hold depth and heading, which is the prerequisite for every autonomy feature.
