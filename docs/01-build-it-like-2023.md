# How I would build SEER in 2023 as a student with little knowledge

This is advice written in 2026, aimed at a 2022-2023 student. It is **not a record of what was actually done**.
Where a choice below is "what I would pick", it is not a claim about SEER's real parts.

## 1. What a 2023 student actually had

- **Knowledge:** basic mechatronics, some Arduino and Python, no ROS, no control theory, no marine experience.
- **Money:** a college mini-project budget, so cheap and generic parts, not a Blue Robotics kit.
- **Open designs:** the BlueROV2 frame layout and the ArduSub / Blue Robotics documentation were public. Copying the
  *design idea* (vectored thrusters, a sealed electronics tube, a tether) was possible without buying their parts.
- **LLMs:** ChatGPT (GPT-3.5 from Nov 2022, GPT-4 from Mar 2023). To my knowledge, knowledge cut-off about Sept 2021,
  no web browsing, no code execution, short context. GitHub Copilot existed. Image and PDF reading did not.

## 2. How to use an LLM back then, safely

| Do | Don't |
|---|---|
| Ask it to *explain* ESCs, PWM, I²C, buoyancy, and to quiz you | Trust a library name or function: 2021-era answers can be outdated or invented. Check the real docs |
| Ask for small, single-purpose Arduino or Python snippets (one function) | Paste a 300-line "complete ROV program" and hope |
| Ask "what could go wrong" about waterproofing, power and wiring | Take pressure, buoyancy or current numbers on trust: calculate them and measure |
| Have it write test cases and help read error messages | Skip the bench test because the code "looks right" |

The rule that makes this work: **the LLM proposes, the datasheet and a bench test decide.**

## 3. The build order I would follow

1. **Learn by floating a bucket, not building a robot.** Spend two weeks on buoyancy, trim and ballast with foam and
   weights in a tub. The most common student-ROV failure is a vehicle that does not float level.
2. **Frame first, from the open design.** HDPE or aluminium plates, six thruster mounts (four horizontal at 45°,
   two vertical), buoyancy foam on top, ballast at the bottom. Mechanical design is where most of Oct to Dec 2022 goes.
3. **One sealed electronics tube.** Acrylic tube with end caps and O-rings, tested with water *without electronics
   inside* (use paper towels) before anything expensive goes in. Add a leak sensor from day one.
4. **Thrusters: buy first, build second.** Brushless motors with 3D-printed ducts and propellers are doable but
   the sealing and efficiency are hard. Start with off-the-shelf sealed motors if you can, and build in-house thrusters
   as a second version. (SEER's first in-house thrusters were not very efficient.)
5. **Make it move on the bench.** A microcontroller that turns six numbers into six ESC signals, with a failsafe.
   See `firmware/thruster_controller` and `software/rov/mixer.py`.
6. **Add the tether and a topside program.** Ethernet tether, a Raspberry Pi in the tube, a laptop topside. Keyboard
   control first, gamepad later. See `software/topside`.
7. **Then the plug-and-play idea (Feb 2023):** make every payload announce itself. See `03-module-standard.md`.
   The trick that makes it feasible for a student: **one tiny microcontroller per module with a 17-byte identity card**,
   so the main computer needs no payload-specific wiring or code to discover it.
8. **Pool test, then the hackathon demo.** Tank first, then a pool. Film everything. Keep a log.

## 4. What I would deliberately *not* do in 2023

- Not try SLAM, DVL or sonar mapping yet. That is the Aug 2023 concept stage, and it needs a vehicle that already
  holds depth and heading reliably.
- Not build a custom flight controller. In 2023 an Arduino-class board for thrusters plus a Pi for logic is enough.
  (A Pixhawk-class controller running ArduSub would be the better route for real autonomy later.)
- Not skip safety: arm switch, watchdog, leak cut-off, a way to cut power from the surface.

## 5. Skills the student would pick up, in order

buoyancy and trim → electronics and waterproofing → PWM and ESCs → serial and I²C → Python networking → state machines
and safety → (later) sensors and estimation. Each step produces something you can film, which is also the evidence
you will want later (see the project notes).
