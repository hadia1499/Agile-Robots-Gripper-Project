# Assembly Guide — Adaptive Anthropomorphic 3-Finger Gripper

This guide covers printing, assembling, wiring, and bringing up the physical
gripper. The mechanism, control code, and simulation are all real; **the
physical prototype has not yet been built or validated**, so treat torque
maps, the pin assignment, and the BOM prices as a starting point to verify.

## 1. Bill of materials
See `BOM.csv`. Two build options are provided:

| Option | Actuators | Control | Approx. cost |
|---|---|---|---|
| Professional | 6× Dynamixel XL330-M288-T + U2D2 | current (≈torque) | ~€400 |
| Budget | 6× MG996R hobby servos | PWM position | ~€249 |

Prices are estimates and need verification against current vendor listings.

## 2. 3D-printed parts
Print from `../cad/parts/` (STL). Suggested settings:

- **palm_base, proximal_phalanx, distal_phalanx, servo_bracket:** PLA, 0.2 mm
  layers, 30–40 % infill, 3 perimeters. These are the rigid structure.
- **fingertip_pad:** TPU 95A, 0.15 mm layers, 15 % infill — compliant pads that
  give the high-traction contact modelled in simulation.
- Add heat-set brass inserts (M2/M2.5) at the marked bosses for servo horns and
  joint pivots.

## 3. Mechanical assembly
1. Press heat-set inserts into the palm and phalanx bosses.
2. Mount each proximal servo to the palm via `servo_bracket`; index the horn at
   the joint zero (fingers straight down, the simulation's `q = 0`).
3. Couple `proximal_phalanx` to the proximal servo horn; route the distal servo
   cable through the proximal channel.
4. Attach `distal_phalanx` to the distal servo; snap/glue the TPU `fingertip_pad`
   onto the distal tip.
5. Repeat for all three fingers (120° apart on the palm rim).
6. (Optional) bond an FSR under each fingertip pad for contact sensing.

## 4. Electronics
Follow `wiring_diagram.png` and `pcb_schematic.png`.

1. Power: servo V+ on its own fused rail (10 A). **Never** power servos from the
   Pi/Arduino logic supply.
2. E-stop: a normally-closed button in series with the servo V+ enable **and**
   wired to the Arduino `ESTOP_PIN` (active-low). Cutting it must remove motor
   power and signal the firmware.
3. Data: Pi ⟷ Arduino over USB serial at 1 Mbps. For the Dynamixel option, the
   Arduino/U2D2 drives the half-duplex TTL bus.

## 5. Firmware & software bring-up
1. Flash `../control/hardware_controller/arduino/motor_control.ino`. Choose the
   variant with `USE_DYNAMIXEL` (1 = Dynamixel, 0 = hobby servo). Verify servo
   IDs (1–6) and the pin map first.
2. On the Pi, install `pyserial` (and ROS2 if using it). Run:
   ```bash
   python3 raspberry_pi_node.py            # standalone, or
   ros2 run gripper raspberry_pi_node      # if packaged
   ```
   Start with `dry_run:=true` to confirm the control loop before enabling power.
3. **Bring-up checklist:** (a) confirm the e-stop kills power; (b) confirm the
   watchdog opens the hand when serial is unplugged; (c) verify each joint moves
   in the correct direction and respects the soft limits in `motor_control.ino`.

## 6. Calibration & tuning
- Set each joint zero to match the simulation convention (`q = 0` straight down,
  positive curls inward).
- Identify the real servos with `../system_id/` (replace the synthetic logs with
  measured step/chirp data), then port `J, B, K` and the impedance gains
  (`K = 8`, `D = 0.18` in simulation) to the hardware controller.
- Grasp set-points from simulation: `q_open = 0`, `q_closed ≈ 0.30 rad`.

## 7. Safety summary
Hard limits in firmware, a command watchdog (fail-safe open), and a hardware
e-stop are all required before running powered grasps near hands.
