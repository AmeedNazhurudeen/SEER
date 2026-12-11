<div align="center">

# SEER &nbsp;·&nbsp; Sea Exploration and Excavation ROV

### A student-built underwater robot with a **plug-and-play** payload system

![ROS 2](https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros&logoColor=white)
![ArduSub](https://img.shields.io/badge/ArduSub-4.7-1f6feb)
![Python](https://img.shields.io/badge/Python-3.10-3776AB?logo=python&logoColor=white)
![Tested](https://img.shields.io/badge/tested-in_simulation_only-orange)

<img src="images/seer_model.png" alt="Rendered model of the SEER vehicle layout" width="760">

</div>

> **About this repository.** SEER started as a college project in 2022. Its original code was lost, so everything here is a
> **2026 re-implementation** of SEER's design ideas. It has been tested in **simulation only**, not on the vehicle.
> The model shown uses open BlueROV2-style geometry; SEER itself was home-built, with its own thrusters.

## The story

```mermaid
timeline
    title SEER
    Oct 2022 : College mini-project : A home-made ROV, no Blue Robotics parts, BlueROV2-style design
    Feb 2023 : Plug-and-play works : Payloads swap on the same vehicle
    Aug 2023 : Autonomy concept : DVL + sonar + SLAM (concept only)
    Later : Hackathon-winning prototype : In-house thrusters : 5G and Beyond Hackathon (TCOE India)
```

## Plug and play: the idea

Every payload carries a **17-byte identity card**. The vehicle scans its eight slots, recognises what was plugged in and loads
the right driver. No rewiring, no re-flashing.

```mermaid
flowchart LR
    subgraph Slots["8 payload slots"]
      L[Light] ~~~ E[Depth / temperature] ~~~ G[Gripper arm]
      S[Sonar] ~~~ C[Camera tilt] ~~~ W[Water quality<br/>pH, turbidity]
    end
    Slots -- identity card --> M[Payload manager]
    M --> R[ROS 2 topics + RViz markers]
    R -- command --> M
```

<div align="center">
<img src="images/payload_bay.png" alt="SEER payload bay design: rails, slots, robotic arm, sonar pod and camera sled" width="860">
<br><sub>The original payload-bay design</sub>
</div>

Details of the card format: [`docs/03-module-standard.md`](docs/03-module-standard.md).

## System

```mermaid
flowchart TB
    Op([Operator]) --> T[teleop<br/>manual always wins]
    A[autopilot<br/>depth + heading hold, timed legs, obstacle stop] --> T
    T --> F{Flight controller}
    F -- "simulation" --> FS[fc_sim + sim_world]
    F -- "real ArduSub (SITL / BlueOS)" --> AS[ardusub_link<br/>MAVLink]
    P[payload_manager<br/>plug and play] --- T
    FS & AS --> Th[6 thrusters]
```

## Verified results

| Test | Result |
|---|---|
| Full ROS 2 stack in a simulated pool | **57 / 57** checks |
| Same stack driving real **ArduSub 4.7.3** firmware (software in the loop) | **12 / 12** checks |
| Unit tests (ROS package + standalone code) | **15 + 31** passed |

Not tested: BlueOS, real hardware, and the Arduino sketches (not compiled). Physics values are placeholders.

## Run it

```bash
git clone https://github.com/AmeedNazhurudeen/SEER.git && cd SEER/ros2_ws
source /opt/ros/humble/setup.bash && colcon build --symlink-install && source tools/env.sh
tools/start_sim.sh            # simulated pool with RViz      (stop: tools/stop_sim.sh)
tools/demo.sh                 # plug three modules, arm, run a mission
tools/run_check.sh            # the 57 checks, headless
```
To test against ArduSub, set `ARDUPILOT_HOME` to a built ArduPilot checkout and run `tools/run_ardusub_check.sh` (needs `pip install pymavlink`).

## Repository

| Folder | Contents |
|---|---|
| [`ros2_ws/`](ros2_ws) | ROS 2 packages: messages, model, nodes, launch and tests |
| [`software/`](software) | The same onboard logic as plain Python, with a small web control page |
| [`firmware/`](firmware) | Arduino sketches for the thruster controller and a plug-in module |
| [`hardware/`](hardware) | Parts list and wiring notes |
| [`docs/`](docs) | Build guide, architecture, module standard, test plan, BlueOS and ArduSub |

Related: **[AMROV](https://github.com/AmeedNazhurudeen/AMROV)**, the semi-autonomous system with DVL, scanning sonar and SLAM.

<div align="center"><sub>Ameed Nazhurudeen · M.Sc. Mobile Robotics, University of Bonn · Third-party credits in <a href="NOTICE">NOTICE</a></sub></div>
