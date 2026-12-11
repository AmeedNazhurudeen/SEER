# Software stack and how it works with BlueOS

## The layers (what runs where)
```
 TOPSIDE COMPUTER (laptop)                      TETHER (Ethernet)               ROV
 ┌──────────────────────────────┐                                   ┌───────────────────────────────────────────┐
 │ ROS 2 Humble: ros2_ws         │  MAVLink over UDP                 │ Raspberry Pi running BlueOS               │
 │  teleop · autopilot ·         │ ◀───────────────────────────────▶ │  • MAVLink Router / MAVLink Endpoints     │
 │  payload manager · logger     │  (BlueOS endpoint = UDP client    │  • MAVLink2REST (port 6040)               │
 │  ardusub_link  ◀── pymavlink  │   to this computer, e.g. 14551)   │  • Mavlink Camera Manager (UDP from 5600) │
 │ QGroundControl (optional)     │                                   │  • extensions (Docker)                    │
 └──────────────────────────────┘                                   └───────────────┬───────────────────────────┘
                                                                         serial / USB │ MAVLink
                                                                        ┌─────────────▼───────────────┐
                                                                        │ Flight controller: ArduSub  │──PWM──▶ 6 ESCs
                                                                        │ (Pixhawk / Navigator class) │         6 thrusters
                                                                        └─────────────────────────────┘
```
**ArduSub** is open-source firmware: it does the fast loops (attitude, depth hold, thruster mixing, failsafes). **BlueOS** is Blue Robotics' open-source operating
system for the Raspberry Pi: it connects the flight controller to the network and runs services. **ROS 2** is the high-level layer on the control computer.
SEER used Blue Robotics' *design* but not their parts; BlueOS and ArduSub are software, so using them does not contradict that .

## What BlueOS provides (from the BlueOS documentation)
- **MAVLink Endpoints manager**: you add serial, UDP and TCP endpoints. A *client* endpoint to the control computer's IP (the docs' example is `192.168.2.1`) is the stable way to feed ROS or Pymavlink.
- **MAVLink2REST** (port 6040): MAVLink messages as a REST/WebSocket API; **Mavlink Camera Manager** (port 6020): video, UDP streams numbered from **5600**; **Ping sonar** distances are forwarded to the autopilot as `DISTANCE_SENSOR`; extensions run as Docker containers on the Pi.
- I did **not** run BlueOS: it needs a Raspberry Pi (or Docker, not installed here). Everything below about BlueOS is from its documentation, not from a test.

## What I built on the software side
| Piece | Where | Does | Tested how |
|---|---|---|---|
| `ardusub_link` | `seer_robot` | ROS 2 ↔ ArduSub over MAVLink (pymavlink): arm/disarm, flight mode, `MANUAL_CONTROL` from `/seer/cmd_vel`, publishes attitude, depth, ESC outputs, status text, sonar from `DISTANCE_SENSOR` | **against real ArduSub 4.7.3 firmware (SITL)**: 12 checks |
| `payload_manager` | `seer_robot` | **plug-and-play** modules (8 slots, 17-byte identity card, hot-plug, commands, RViz markers) | 20+ checks in the simulated pool + unit tests |
| `autopilot` | `seer_robot` | depth hold, heading hold, timed-leg mission, sonar obstacle limit | simulated pool |
| `teleop` | `seer_robot` | operator vs autonomy arbitration (operator always wins) | simulated pool |
| `fc_sim`, `sim_world` | `seer_robot` | a flight-controller stand-in and a pool simulation, so everything runs without ArduSub | simulated pool |
| `data_logger`, `status` | `seer_robot` | JSON-lines log, one-line status | simulated pool |
| standalone Python + Arduino sketches | `software/`, `firmware/` | the original-style onboard code (no ROS): mixer, module scan, Flask page | 31 tests; Arduino code **not compiled** |

## How a command travels (real vehicle through BlueOS)
1. Operator input becomes `/seer/cmd_vel_manual` (a `geometry_msgs/Twist`); the autopilot may publish `/seer/cmd_vel_auto`. `teleop` picks one: **manual wins**.
2. `ardusub_link` converts the chosen `/seer/cmd_vel` to MAVLink `MANUAL_CONTROL` (x forward, y right, z 0-1000 with 500 neutral, r clockwise; ROS uses x forward, y left, z up, yaw counter-clockwise, so the signs are flipped for sway and yaw) at 20 Hz, plus a 1 Hz GCS heartbeat (ArduSub treats a silent controller as lost).
3. The packets go over UDP through the BlueOS MAVLink endpoint to the flight controller. **ArduSub** mixes them into six ESC pulses (1100-1900 µs). In the simulation I measured forward = `[1400,1400,1600,1600,1500,1500]` µs, and sway and yaw match my mixer's signs.
4. ArduSub reports back (`ATTITUDE`, `VFR_HUD`, `SERVO_OUTPUT_RAW`, `STATUSTEXT`); `ardusub_link` republishes them as `/seer/imu`, `/seer/depth`, `/seer/esc`, `/seer/alerts`, `/seer/state`.
5. Plug-and-play payloads are a **separate** bus: modules identify themselves to the Pi (or the simulated slot bus), independent of the flight controller. Their data reaches ROS through `payload_manager`.

## To use it on a real vehicle
1. In BlueOS, **MAVLink Endpoints → add a UDP client endpoint** to the control computer's IP, say port 14551.
2. `ros2 launch seer_sim sim.launch.py fcu:=ardusub connection:=udpin:0.0.0.0:14551 use_rviz:=false` (or `tcp:127.0.0.1:5760` for SITL).
3. **Start with read-only checks**: confirm `/seer/state` shows the real flight mode and `/seer/imu` follows the vehicle **before** arming. Test thrusters with propellers off and the vehicle out of water; check each thruster's direction first.
4. Treat `MANUAL_CONTROL` as live control: keep the surface power cut-off in reach.

## Not done yet (honest list)
BlueOS itself; MAVROS (needs the pending `sudo apt` step; `ardusub_link` does the same job meanwhile); video from BlueOS (UDP 5600 → ROS image); ALT_HOLD / depth hold through ArduSub (the autopilot here holds depth in ROS); a real depth sensor path in SITL (it reports none); BlueOS extensions; the Arduino firmware is uncompiled.
