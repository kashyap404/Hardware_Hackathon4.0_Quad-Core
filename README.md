<div align="center">

# Quadcore

### Zero-gap 3-jaw adaptive gripper

One servo. Three self-centering jaws. Grips anything from Ø76 mm down to 0 mm.

**Team 43 · PCB Cupid Hardware Hackathon 4.0**
*Adaptive Robotic End-Effector Mechanisms for Industrial Automation*

</div>

---

## Simulation

Before building the hardware we tested the pick-and-place task on a Franka Emika arm in MuJoCo.

<p align="center">
  <img src="mujoco_1.jpeg" alt="Franka Emika arm in MuJoCo about to pick an object" width="720">
</p>

<p align="center">
  <video src="img/mujoco_2.mp4" controls muted loop width="720"></video>
  <br>
  <em>Full pick-and-place sequence. If the video does not play, open <a href="img/mujoco_2.mp4">mujoco_2.mp4</a>.</em>
</p>

The simulation shows the intended use: the arm approaches, the gripper closes until it meets the
object, holds it, moves it, and releases it.

---

## Table of contents

1. [Problem](#problem)
2. [Our approach](#our-approach)
3. [Why it is different](#why-it-is-different)
4. [Mechanism](#mechanism)
5. [Electronics](#electronics)
6. [Firmware](#firmware)
7. [Repository layout](#repository-layout)
8. [Build guide](#build-guide)
9. [Calibration](#calibration)
10. [Usage](#usage)
11. [Known limitations](#known-limitations)
12. [Future work](#future-work)
13. [Team](#team)

---

## Problem

Industrial lines handle parts that differ in shape, size, weight, rigidity and surface texture.
Changing fingers for every part costs time. The brief asked for an end-effector that:

- adapts to different objects **without mechanical reconfiguration**
- applies **controlled grip force**
- can **verify that an object has been released**

## Our approach

| Area | Choice |
|---|---|
| Actuation | One MG995 servo turns a scroll cam |
| Jaws | Three radial jaws, 120° apart, driven by pins riding in spiral slots |
| Grip range | Ø76 mm open to 0 mm closed (cam travel 114.6°) |
| Contact sensing | CAP1203 capacitive touch on jaw 1, jaw 2 and the palm |
| Force estimate | Servo's internal potentiometer, read by the ADC |
| Controller | GLYPH C3 (ESP32-C3) |
| Power | 24 V in, MP1584 bucks to 5.00 V (logic) and 6.00 V (servo) |

Everything comes from the hackathon parts list. There is no current sensor, so the
gap between **commanded** and **measured** angle stands in for grip torque.

## Why it is different

| Typical end-effector | Limitation | Quadcore |
|---|---|---|
| Two-finger parallel gripper | Off-centre on round parts, fixed stroke | Three-point self-centering, continuous 0 to 76 mm |
| Vacuum / suction | Needs an air supply, fails on porous or rough surfaces | Purely mechanical |
| Soft / fin-ray | Low payload, imprecise | Rigid jaws with a limited squeeze |
| Commercial adaptive grippers | Force sensors, high cost | Pot feedback plus capacitive sensing, low cost |

---

## Mechanism

A 3 mm acrylic cam has three spiral slots. Each jaw carrier has a pin that rides in a slot, so
turning the cam moves all three jaws in or out together. The slot is linear:

- about **19 mm of jaw radius per radian** of cam rotation
- jaw diameter = `76 mm × (1 − θ / 114.6°)`
- at the firmware's 60°/s servo speed the jaws move at about 20 mm/s

Because the jaw width follows the servo angle, the pot reading gives the **object width**.

| Part | Process | File |
|---|---|---|
| Cam and top plate | 3 mm acrylic, laser cut | `cad/ALL_LASER_PARTS_3mm_acrylic_cam_and_top_plate.dxf` |
| Servo deck and 3 carriers | 3D printed | `cad/PLATE_A_deck_plus_3_carriers.stl` |
| Guide plate and 3 claw tips | 3D printed | `cad/PLATE_B_guide_plus_3_claw_tips.stl` |

### Fasteners (from the CAD hole sizes)

| Joint | Fastener |
|---|---|
| Claw tip to carrier (6) | M3 x 25 + nut |
| Deck to guide bosses (3) | M3 x 10 |
| Top plate to pillars (3) | M3 x 10 |
| Cam to servo horn (4) | M3 x 10 + nut |
| PCB to deck (4) | M3 x 8 mm standoffs |

Check the servo-ear and PCB hole patterns against your own printed deck before assembling.

---

## Electronics

Custom 2-layer carrier PCB, 90 x 56 mm, 1.6 mm FR4, mounted on 4 standoffs on the servo deck.

```
24 V adapter -> J1 -> C1 -> U1 (MP1584, 5.00 V) -> JP1 -> +5V -> GLYPH C3, TVS D1
                        \-> U2 (MP1584, 6.00 V) -> JP2 -> +6V -> servo (J2)
```

- The servo has **its own buck** (it can draw about 2 A at stall), which keeps motor noise off the ESP32.
- **JP1** is a removable jumper. Remove it before connecting USB, because the 5 V rail has no diode back to the port.
- **D1** (SMBJ5.0A) clamps spikes on the 5 V rail.

### Pin map

| Function | GPIO | Notes |
|---|---|---|
| Servo PWM | IO10 | 50 Hz, 500 to 2500 us, pulled low by R1 at boot |
| Pot feedback | IO3 | wiper voltage divided by 2 by R2/R3 |
| I2C SDA / SCL | IO4 / IO5 | Qwiic port to the CAP1203 |

Avoid IO2, IO8, IO9 (boot straps) and IO18, IO19 (USB).

---

## Firmware

Arduino-ESP32 core 3.x, split into small modules:

| File | Role |
|---|---|
| `config.h` | Pins, calibration numbers and tuning values |
| `servo_motor` | Angle to pulse, speed-limited movement |
| `position` | Pot reading to angle to jaw width |
| `cap_sensor` | CAP1203 touch bits and signal strength |
| `grip` | Contact detection, squeeze and slip detection |
| `quadcore_base.ino` | Serial commands and CSV logging |

### How a grip works

1. **Close** slowly (30°/s).
2. **Contact** is detected by a touch on jaw 1 or 2, or when the commanded angle keeps
   advancing while the pot barely moves (this catches plastic and wood).
3. **Hold:** read the real jaw position, report the width, and command 4° further. The jaws
   cannot get there, so that gap is the grip force.
4. **Watch for slip:** the jaws creeping inward, or a touch signal fading, for 100 ms.
5. **Recover:** close again and squeeze 2° harder, up to 3 times, then report `lost`.

### Safety

- Commands are clamped to the calibrated open and closed limits
- A stall guard holds position if the jaws are blocked
- The watchdog and the PWM pull-down make the servo go limp if the code hangs

### CSV log (10 Hz)

```
ms,cmd_deg,pos_deg,dia_mm,pot_mv,jaw1,jaw2,palm,d_jaw1,d_jaw2,d_palm,state,width_mm,slips
```

---

## Repository layout

```
.
├── README.md
├── mujoco_1.jpeg
├── mujoco_2.mp4
├── cad/
│   ├── ALL_LASER_PARTS_3mm_acrylic_cam_and_top_plate.dxf
│   ├── PLATE_A_deck_plus_3_carriers.stl
│   └── PLATE_B_guide_plus_3_claw_tips.stl
└── firmware/quadcore_base/
    ├── quadcore_base.ino
    ├── config.h
    ├── servo_motor.h / .cpp
    ├── position.h / .cpp
    ├── cap_sensor.h / .cpp
    └── grip.h / .cpp
```

---

## Build guide

1. Print the two STL plates. Laser-cut the DXF from 3 mm acrylic.
2. Assemble the carriers, claw tips and guide plate. Check that all three jaws slide freely.
3. Mount the servo in the deck. Fit the cam to the horn with the jaws half open.
4. Solder the PCB. **Test-fit the MP1584 modules before soldering**, because their hole spacing is from the datasheet.
5. Bring up power:
   1. With the GLYPH out, JP1 open and JP2 not linked, apply 24 V.
   2. Trim U1 to 5.00 V and U2 to 6.00 V.
   3. Switch off, fit JP1, solder the JP2 link.
6. Plug in the GLYPH, connect the servo (brown wire to GND) and the CAP1203.

---

## Calibration

1. Remove JP1, connect USB, and power 24 V.
2. Open Serial Monitor at 115200 baud with newline line ending.
3. With the cam disconnected, send `u1500`. Fit the cam with the jaws half open.
4. Step `u` in increments of 50 us or less until fully open. Send `p`, and copy `us` and `mv` into `OPEN_US` and `OPEN_MV`.
5. Step until the jaws just touch. Send `p`, and copy into `CLOSED_US` and `CLOSED_MV`.
6. Set `CALIBRATED = true` and re-flash.

The cam slot has only a few degrees of spare travel past each end. Stop jogging as soon as the servo buzzes.

---

## Usage

| Command | Action |
|---|---|
| `g` | Grip: close until contact, then hold |
| `o` | Open |
| `c` | Close fully |
| `d40` | Move to 40 mm opening |
| `u1500` | Raw servo pulse (setup only) |
| `s` | Servo off |
| `p` | Print pulse and pot reading |
| `r` | Recalibrate touch sensor |
| `l` | Toggle logging |

---

## Known limitations

- **Force is estimated, not calibrated.** It is a rough torque proxy.
- **Slip detection is partial.** A hard, parallel-sided, non-conductive object can slide without moving the jaws or changing touch. It is only noticed once it leaves the jaws.
- **Release verification** uses touch on two jaws. For plastic parts, only the jaw position confirms release. Jaw 3 has no touch sensor.
- Holding a rigid object keeps the servo under load. Check servo and buck heat before long holds.

## Future work

- Current sensor or a load cell on one jaw for calibrated force
- Touch electrode on the third jaw
- Integration with the simulated Franka Emika arm for hardware-in-the-loop tests

---

## Team

**Team 43** · PCB Cupid Hardware Hackathon 4.0

| Name | Role |
|---|---|
| Kashyap | Firmware |
| _add teammates_ | _add roles_ |
