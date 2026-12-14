# Hardware notes

A **reconstruction** written in 2026: parts to choose and how to wire them. It is not a record of the exact parts used on the original vehicle,
and it is not a tested schematic. Original mechanical parts are shown in [`images/original/`](../images/original).

```mermaid
flowchart LR
    Bat[Battery] --> F[fuse] --> Sw[switch] --> PD[power distribution]
    PD --> ESC[6 ESCs] --> Th[6 thrusters]
    PD --> Reg[5 V regulator] --> Pi[Raspberry Pi] & Ard[Arduino] & Bus[module bus]
    Pi -->|USB serial| Ard -->|PWM| ESC
    Pi <-->|I²C| Bus
    Pi <-->|Ethernet tether| Top[topside laptop]
    Leak[leak probe] --> Ard
```

## Module connector (one per slot)
| Pin | Signal |
|:--:|---|
| 1 | +5 V |
| 2 | Ground |
| 3 | SDA (I²C) |
| 4 | SCL (I²C) |

Lights and gripper take power from a separate 2-pin connector, never through the signal connector.

- [`BOM.csv`](BOM.csv): parts list
- [`wiring.md`](wiring.md): wiring rules before any water test
