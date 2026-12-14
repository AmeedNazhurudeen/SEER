<div align="center">

<img src="images/banner.svg" alt="SEER: Sea Exploration and Excavation ROV, a home-built underwater robot with plug-and-play payloads" width="100%">

![ROS 2](https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros&logoColor=white)
![ArduSub](https://img.shields.io/badge/ArduSub-4.7-1f6feb)
![Python](https://img.shields.io/badge/Python-3.10-3776AB?logo=python&logoColor=white)
![CAD](https://img.shields.io/badge/CAD-SolidWorks_2022_·_Oct_2023-f0c434)
![Tested](https://img.shields.io/badge/code_tested-in_simulation_only-orange)

**[Story](#-the-story) · [Original design](#-the-original-design-2023) · [Plug and play](#-plug-and-play) · [How it moves](#-how-it-moves) · [System](#-system) · [Safety](#-safety) · [Run it](#-run-it) · [Team](#-team)**

</div>

> [!IMPORTANT]
> **What is old and what is new.** SEER was built as a college project from 2022. Its original **code was lost**, but **mechanical design files
> survive**. All the code in this repository is a **2026 re-implementation** of SEER's ideas, tested in **simulation only**, never on the vehicle.

| | Part of the project | Where it comes from |
|:--:|---|---|
| 🟡 | Vehicle concept, plug-and-play idea, prototype | The 2022–2023 project |
| 🟡 | CAD parts and 3D-print files | Original files; SolidWorks exports dated **12–14 October 2023** |
| 🟡 | Payload-bay design diagram | Original project design |
| 🔵 | ROS 2 workspace, onboard software, firmware sketches | Re-written in 2026 |
| 🔵 | Vehicle model, simulation, tests, these pages | Made in 2026 |

## 🌊 The story

```mermaid
timeline
    title SEER
    Oct 2022 : College mini-project : Home-made ROV without Blue Robotics parts : BlueROV2-style design
    Feb 2023 : Plug and play works : Payloads swap on the same vehicle
    Aug 2023 : Autonomy concept : DVL, sonar and SLAM : concept only
    Oct 2023 : CAD exported : hull, trays, clamps, frame
    Later : Hackathon-winning prototype : In-house thrusters : 5G and Beyond Hackathon (TCOE India)
```

The goal was simple: **one low-cost vehicle that can do many jobs**, by swapping payloads instead of building a new robot for each task.

## 📐 The original design (2023)

<div align="center">
<img src="images/original/spectre_logo.png" alt="Spectre Robotics team logo" width="180">
</div>

These pictures are rendered directly from the team's design files. Sizes are read from the files.

<img src="images/original/hull.png" alt="Front cap, back end cap, dome lock ring, back enclosure, acrylic tube and dome" width="100%">

<img src="images/original/internals.png" alt="Component trays, battery plates, battery holder and ring bracket" width="100%">

<img src="images/original/mounts.png" alt="Frame, tube clamps and side parts" width="100%">

The parts were sliced for 3D printing on a Creality Ender-3. More on the files: [`images/original/`](images/original).

## 🔌 Plug and play

Every payload carries a small **identity card**. The vehicle scans its slots, reads each card and loads the right driver: no rewiring, no re-flashing.

<img src="images/slots.svg" alt="Eight payload slots on I2C addresses 0x20 to 0x27 and the module types" width="100%">

<img src="images/identity_card.svg" alt="Layout of the 17-byte identity card" width="100%">

```mermaid
sequenceDiagram
    autonumber
    participant M as Module
    participant C as Onboard computer
    participant O as Operator
    M->>C: plugged into a free slot
    loop every scan
        C->>M: read 17 bytes
        M-->>C: identity card
    end
    C->>C: check magic, version, type, checksum
    C-->>O: new module appears, for example light 0
    O->>C: command, for example brightness 180
    C->>M: write register 0x20
    M--xC: unplugged
    C-->>O: removed after 2 missed scans
```

<details>
<summary><b>Original payload-bay design diagram</b></summary>
<br>
<img src="images/payload_bay.png" alt="SEER payload bay design: rails, slots, robotic arm, sonar pod and camera sled" width="100%">
</details>

Full specification: [`docs/03-module-standard.md`](docs/03-module-standard.md).

## 🧭 How it moves

<table>
<tr>
<td width="52%"><img src="images/thrusters.svg" alt="Top view of the six thrusters: four horizontal at 45 degrees and two vertical" width="100%"></td>
<td>

| Motion | FL | FR | RL | RR | VL | VR |
|---|:--:|:--:|:--:|:--:|:--:|:--:|
| Forward | + | + | + | + | | |
| Slide left | − | + | + | − | | |
| Turn left | − | + | − | + | | |
| Up | | | | | + | + |
| Roll (left side up) | | | | | + | − |

Reverse the signs for the opposite motion. If a mix asks any thruster for more than full power, all of them are scaled together, so the direction stays right.

ESC pulses: **1100 – 1900 µs**, neutral **1500 µs**.

</td>
</tr>
</table>

<div align="center">
<img src="images/seer_model.png" alt="3D model of the vehicle layout used in the simulation" width="720">
<br><sub>Simulation model (2026). It uses open BlueROV2-style geometry; SEER itself was home-built, with its own thrusters.</sub>
</div>

## 🧩 System

**ROS 2 workspace** ([`ros2_ws/`](ros2_ws))

```mermaid
flowchart LR
    Op([Operator]) -->|manual| T[teleop<br/>manual always wins]
    A[autopilot<br/>depth and heading hold<br/>timed legs, obstacle stop] -->|auto| T
    T -->|cmd_vel| F{flight controller}
    F -->|simulation| S[fc_sim + sim_world]
    F -->|MAVLink| AS[ardusub_link<br/>ArduSub]
    P[payload_manager<br/>plug and play] <--> Mods[(8 slots)]
    S --> Th[6 thrusters]
    AS --> Th
    S & AS --> L[status_node, data_logger]
```

**Standalone version, small enough for a student build** ([`software/`](software) + [`firmware/`](firmware))

```mermaid
flowchart LR
    B[Browser page<br/>keyboard or gamepad] -->|UDP 5005| Pi[Raspberry Pi<br/>mixer, modules, safety]
    Pi -->|UDP 5006| B
    Pi -->|serial| Ard[Arduino<br/>6 ESC pulses, leak, failsafe]
    Pi <-->|I²C| Mods[plug-in modules]
    Ard --> ESC[6 ESCs and thrusters]
```

## 🛟 Safety

```mermaid
stateDiagram-v2
    [*] --> Disarmed : power on
    Disarmed --> Armed : arm request and all sticks at zero
    Armed --> Disarmed : operator disarms
    Armed --> Disarmed : no command for 1 s
    Disarmed --> Leak : leak detected
    Armed --> Leak : leak detected
    note right of Leak : stays latched until power cycle
```

The Arduino sketch has its own 500 ms silence failsafe, meant to stop the thrusters if the program on the Pi crashes (sketch not compiled yet).

## ✅ Tests

| Test (run in December 2026) | Result |
|---|---|
| Full ROS 2 stack in a simulated pool | **57 / 57** checks |
| Same stack driving real **ArduSub 4.7.3** firmware (software in the loop) | **12 / 12** checks |
| Unit tests (ROS package + standalone code) | **15 + 31** passed |

**Not tested:** real hardware, BlueOS, and the Arduino sketches (not compiled). Physics values in the simulation are placeholders.

## ▶ Run it

```bash
git clone https://github.com/AmeedNazhurudeen/SEER.git && cd SEER/ros2_ws
source /opt/ros/humble/setup.bash && colcon build --symlink-install && source tools/env.sh
tools/start_sim.sh            # simulated pool with RViz      (stop: tools/stop_sim.sh)
tools/demo.sh                 # plug three modules, arm, run a mission
tools/run_check.sh            # the 57 checks, headless
```

To test against ArduSub, set `ARDUPILOT_HOME` to a built ArduPilot checkout and run `tools/run_ardusub_check.sh` (needs `pip install pymavlink`).

No ROS? The standalone version runs with plain Python: see [`software/`](software).

## 🗂 Repository map

| Folder | What is inside |
|---|---|
| [`images/original/`](images/original) | Renders of the 2023 design files and the team logo |
| [`ros2_ws/`](ros2_ws) | ROS 2 messages, vehicle model, nodes, launch and tests |
| [`software/`](software) | The onboard logic as plain Python, with a web control page |
| [`firmware/`](firmware) | Arduino sketches for the thruster controller and a plug-in module |
| [`hardware/`](hardware) | Parts list and wiring notes |
| [`docs/`](docs) | Build guide, architecture, module standard, test plan, software stack |

## 🚧 Not built

Camera streaming on the vehicle, and any autonomy on real hardware. The August 2023 idea (DVL, sonar, SLAM) was a concept at the time.
It was implemented later, in 2026 and in simulation, in **[AMROV](https://github.com/AmeedNazhurudeen/AMROV)**.

## 👥 Team

**Spectre Robotics.** The original vehicle design and concept belong jointly to:

| | Role |
|---|---|
| **Ameed Nazhurudeen** | Lead: core concept, ROS, control screen |
| **Karthik** | Mechanical systems, design support |
| **Bala** | Electrical systems |
| **Muthu** | Integration and assembly |

<div align="center"><sub>Repository maintained by Ameed Nazhurudeen, M.Sc. Mobile Robotics, University of Bonn · Third-party credits in <a href="NOTICE">NOTICE</a></sub></div>
