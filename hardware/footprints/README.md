# PCB Footprints

Placeholder for KiCad footprint files (`.kicad_mod`) used by the breakout PCB
in `../pcb_schematic.png`. The functional schematic is provided as an image;
the editable KiCad project/footprints are a TODO for the physical build.

Expected footprints:
- `servo_header_3p.kicad_mod` — 2.54 mm 3-pin (Signal/V+/GND) ×6
- `fsr_header_2p.kicad_mod` — FSR connection ×3
- `estop_screw_terminal.kicad_mod` — 2-pin NC e-stop
- `barrel_jack_5.5x2.1.kicad_mod` — power input

To regenerate: import the standard KiCad `Connector_PinHeader_2.54mm` and
`TerminalBlock` libraries; no custom land patterns are required.
