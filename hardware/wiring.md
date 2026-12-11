# Wiring (reconstruction notes, not a tested schematic)

```
Battery ──fuse──switch──┬── power distribution ──┬── 6 × ESC ── 6 × thruster
                        │                         ├── 5 V regulator ── Raspberry Pi, Arduinos, module bus
                        │                         └── lights / gripper (own connectors)
Raspberry Pi ──USB serial── Arduino (thruster controller) ──PWM pins 3,5,6,9,10,11── ESC signal wires
Raspberry Pi ──I²C (SDA, SCL)──┬── slot 0x20 … slot 0x27 (4-pin connectors: 5V, GND, SDA, SCL)
Leak probe ── Arduino pin 2 (external pull-down, HIGH = wet)
Raspberry Pi ──Ethernet── tether ── topside laptop
```

Rules worth keeping:
1. Common ground between the Pi, the Arduino and every ESC signal.
2. ESC power never runs through the signal connectors. Only 5 V logic and I²C do.
3. I²C pull-ups once per bus, not once per module. Keep cable runs short, and test the real length.
4. Test everything dry, then with the vehicle in a tub, **propellers off** until polarity is checked.
5. A surface-accessible power cut-off is mandatory before any water test.
