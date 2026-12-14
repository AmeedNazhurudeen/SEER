# Firmware (Arduino)

Written in 2026. **Not compiled or flashed yet**: treat as a starting point.

| Sketch | Board | Does |
|---|---|---|
| `thruster_controller/` | Uno or Nano class | Drives six ESCs from the Pi's serial commands; failsafe and leak cut-off |
| `module_node/` | Nano or ATtiny class | Makes a payload plug-and-play: serves its 17-byte identity card over I²C |

## Thruster controller
```
Serial 115200 baud, one line per update:   T,u1,u2,u3,u4,u5,u6      (microseconds, order FL FR RL RR VL VR)
```
| Pin | Use |
|---|---|
| 3, 5, 6, 9, 10, 11 | ESC signals for thrusters 1 to 6 |
| 2 | Leak probe (external pull-down, HIGH means wet) |

```mermaid
flowchart LR
    L[line from the Pi] --> C{valid, 6 values?}
    C -->|yes| W[write ESC pulses]
    C -->|no| I[ignore]
    W --> Q{silent for 500 ms<br/>or leak?}
    Q -->|yes| N[all ESCs neutral]
```

## Plug-in module
The sketch is a **light** module. For another payload, change `TYPE_ID`, `NAME` and the register handlers,
following [`docs/03-module-standard.md`](../docs/03-module-standard.md).
