# SEER ROV: ROS 2 workspace

SEER (also published as AMROV). Reconstruction written in Dec 2026, **simulation-tested only, never run on a real SEER**.

```mermaid
flowchart LR
    M[seer_msgs<br/>messages and services] --> R[seer_robot<br/>nodes and logic]
    M --> S[seer_sim<br/>launch and settings]
    D[seer_model<br/>URDF and meshes] --> S
    R --> S
```

| Package | Contents |
|---|---|
| `seer_msgs` | 7 messages, 3 services (module card/list/command, thruster PWM, vehicle state, alerts, autopilot state; plug/unplug/set-mode) |
| `seer_model` | URDF (BlueROV2-standard frame, 6 in-house-style thrusters, 8 payload slots, IMU/camera/sonar frames, battery front plate), RViz config |
| `seer_robot` | 8 nodes and the pure logic (mixer, payload standard v1.1, autopilot, safety, arbiter, dynamics), 15 unit tests |
| `seer_sim` | `sim.launch.py`, `params.yaml` |

## Run (nothing starts until you call it)
```bash
cd ros2_ws && source tools/env.sh                     # ROS domain 78, localhost only
colcon build --symlink-install
tools/start_sim.sh                                    # simulated pool + RViz (stop: tools/stop_sim.sh)
tools/demo.sh                                         # plug 3 modules, arm, run the 2-leg mission
tools/run_check.sh                                    # headless, 57 checks, shuts itself down (~3 min)
tools/run_ardusub_check.sh                            # ROS stack <-> real ArduSub firmware (SITL), 12 checks (~2 min)
python3 -m pytest -q src/seer_robot/test              # 15 unit tests
```
Drive by hand: `ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/seer/cmd_vel_manual` after `ros2 service call /seer/arm std_srvs/srv/SetBool "{data: true}"`.

## Topics and services
| Name | Type | Meaning |
|---|---|---|
| `/seer/cmd_vel_manual`, `/seer/cmd_vel_auto` → `/seer/cmd_vel` | Twist | operator, autopilot, arbitrated (manual wins); `/seer/cmd_source` says which |
| `/seer/esc` | ThrusterPWM | six ESC pulses in µs (FL FR RL RR VL VR in sim; ArduSub motor order 1-6 with the ArduSub link) |
| `/seer/state`, `/seer/alerts` | VehicleState, SystemAlert | armed/reason/leak; module, obstacle, flight-controller messages |
| `/seer/imu`, `/seer/depth`, `/seer/sonar`, `/seer/camera/image`, `/seer/leak` | sensors | simulated pool, or from ArduSub through `ardusub_link` |
| `/seer/modules`, `/seer/module_command`, `/seer/module_markers` | plug-and-play | latched module list, commands, RViz markers |
| `/seer/arm`, `/seer/autonomy`, `/seer/set_mode` | services | arm (SetBool), enable autonomy (SetBool), ArduSub flight mode |
| `/seer/autopilot/hold`, `/seer/mission/start`, `/seer/mission/stop`, `/seer/autopilot/state` | autopilot | depth+heading hold, timed legs, state |
| `/seer/plug_module`, `/seer/unplug_module` | services | simulate hot-plugging `light env gripper sonar camera water_quality generic` into slots 0-7 |
| `/seer/sim/inject_leak`, `/seer/sim/reset` | services | simulation tools |

## Honest limits
Physics numbers (mass, drag, thrust, pool size) are **placeholders**. SEER has no position sensor, so there are **no position waypoints**: missions are timed legs
(heading, depth, duration, surge). No DVL, SLAM, coral, YOLO or Jetson (never built for SEER). RViz was opened by the sim launcher but its look is unreviewed.
