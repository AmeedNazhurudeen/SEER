# Onboard software (plain Python)

A small version of SEER's logic that needs **no ROS**. Written in 2026, simulation-tested only.

```mermaid
flowchart LR
    T[topside/app.py<br/>web page] -->|commands, UDP 5005| M[rov/main.py<br/>50 Hz loop]
    M -->|telemetry, UDP 5006| T
    M --> V[vehicle.py]
    V --> S[safety.py<br/>arm, watchdog, leak]
    V --> X[mixer.py<br/>6 thrusters]
    V --> R[modules.py<br/>identity cards, hot-plug]
    R --> B[bus.py<br/>I²C or simulated]
```

## Try it on a laptop (no hardware)
```bash
cd software
pip install -r topside/requirements.txt      # Flask, for the web page
python3 -m rov.main --sim                    # terminal 1: the vehicle, simulated
python3 topside/app.py                       # terminal 2: control page at http://localhost:5000
python3 -m pytest -q tests                   # 31 unit tests
```
On the vehicle's computer, leave out `--sim` and give the Arduino's port with `--serial /dev/ttyUSB0` (**not yet tried on hardware**).

| File | Does |
|---|---|
| `rov/config.py` | Every tunable number, including thruster polarity |
| `rov/mixer.py` | Turns surge, sway, heave, yaw and roll into six thrust values |
| `rov/modules.py` | The plug-and-play standard and drivers for light, depth/temperature and gripper |
| `rov/safety.py` | Arm, watchdog and latched leak logic |
| `rov/bus.py` | Real I²C bus or a simulated one |
| `topside/` | The operator's web page |
