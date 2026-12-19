<div align="center">

# Quadcore

### Zero-gap 3-jaw adaptive gripper

One servo. Three self-centering jaws. Grips anything from Ø76 mm down to 0 mm.

**Team 43 · PCB Cupid Hardware Hackathon 4.0**
*Adaptive Robotic End-Effector Mechanisms for Industrial Automation*

</div>

<p align="center">
  <img src="img/real_2.jpeg" alt="Quadcore gripper" width="720">
</p>

<p align="center">
  <img src="img/real_3.jpeg" alt="Quadcore gripper" width="720">
</p>

---

## Simulation

Before building the hardware, we tested the pick-and-place task on a Franka Emika arm in MuJoCo.

<p align="center">
  <img src="img/mujoco_1.jpeg" alt="Franka Emika arm in MuJoCo about to pick an object" width="720">
</p>

<p align="center">
  <video src="img/mujoco_2.mp4" controls muted loop width="720"></video>
  <br>
  <em>Pick-and-place sequence. If the video does not play, open <a href="img/mujoco_2.mp4">img/mujoco_2.mp4</a>.</em>
</p>

---

## Hardware

<p align="center">
  <img src="img/real_1.jpeg" alt="Assembled Quadcore gripper" width="560">
</p>

<p align="center">
  <img src="img/pcb_1.jpeg" alt="Quadcore carrier PCB, view 1" width="360">
  <img src="img/pcb_2.jpeg" alt="Quadcore carrier PCB, view 2" width="360">
</p>

---

## Problem

Industrial lines handle parts that differ in shape, size, weight, rigidity and surface texture.
Swapping fingers or tooling for every part costs time and needs a person. The hackathon brief
asks for an end-effector that:

- adapts to different objects **without mechanical reconfiguration**
- applies **controlled grip force**
- can **verify that an object has been released**

## Target users

| User | Why Quadcore fits |
|---|---|
| Small manufacturers and workshops | One low-cost gripper for mixed parts, instead of a tool changer |
| Labs and robotics clubs | A cheap, hackable end-effector for pick-and-place research |
| Educators and students | A complete, documented mechanism, electronics and firmware to learn from |
| Prototype and bin-picking cells | Handles round, odd-shaped and soft items without re-teaching the grip |

It is a prototype for light parts, not a certified industrial component (see
[Limitations](#limitations)).

## Our approach

| Area | Choice |
|---|---|
| Actuation | One MG995 servo turns a scroll cam |
| Jaws | Three radial jaws, 120° apart, driven by pins riding in spiral slots |
| Grip range | Ø76 mm open to 0 mm closed (cam travel 114.6°) |
| Contact sensing | CAP1203 capacitive touch on jaw 1, jaw 2 and the palm |
| Force estimate | The servo's internal potentiometer, read by the ADC |
| Controller | GLYPH C3 (ESP32-C3) |
| Power | 24 V in, MP1584 bucks to 5.00 V (logic) and 6.00 V (servo) |

All parts come from the hackathon parts list. There is no current sensor, so the gap
between **commanded** and **measured** servo angle stands in for grip torque.

### Why it is different

| Typical end-effector | Limitation | Quadcore |
|---|---|---|
| Two-finger parallel gripper | Off-centre on round parts, fixed stroke | Three-point self-centering, continuous 0 to 76 mm |
| Vacuum / suction | Needs an air supply, fails on porous or rough surfaces | Purely mechanical |
| Soft / fin-ray | Low payload, imprecise | Rigid jaws with a limited squeeze |
| Commercial adaptive grippers | Force sensors, high cost | Pot feedback plus capacitive sensing, low cost |

### How the mechanism works

A 3 mm acrylic cam has three spiral slots. Each jaw carrier has a pin that rides in a slot, so
turning the cam moves all three jaws in or out together. The slot is linear:

- about **19 mm of jaw radius per radian** of cam rotation
- jaw diameter = `76 mm × (1 − θ / 114.6°)`
- the pot reading therefore gives the **object width**

---

## Repository layout

```
Hardware_Hackathon4.0_Quad-Core/
├── README.md
├── BOM.md
├── BOM.csv
├── img/
│   ├── mujoco_1.jpeg
│   ├── mujoco_2.mp4
│   ├── pcb_1.jpeg
│   ├── pcb_2.jpeg
│   ├── real_1.jpeg
│   ├── real_2.jpeg
│   └── real_3.jpeg
├── cad/
│   ├── ALL_LASER_PARTS_3mm_acrylic_cam_and_top_plate.dxf   (3 mm acrylic, laser cut)
│   ├── PLATE_A_deck_plus_3_carriers.stl                    (3D print)
│   └── PLATE_B_guide_plus_3_claw_tips.stl                  (3D print)
└── firmware/quadcore_base/
    ├── quadcore_base.ino
    ├── config.h
    ├── servo_motor.h / .cpp
    ├── position.h / .cpp
    ├── cap_sensor.h / .cpp
    └── grip.h / .cpp
```

---

## Bill of materials

The full parts list, prices and sourcing notes are in [BOM.md](BOM.md) (also as [BOM.csv](BOM.csv)).
Total spent: **₹3,447** of the ₹5,000 budget.

---

## Wiring

The carrier PCB is 90 × 56 mm, 2-layer FR4, mounted on four 8 mm standoffs.

```
24 V adapter -> J1 -> C1 -> U1 (MP1584, 5.00 V) -> JP1 -> +5V -> GLYPH C3, TVS D1
                        \-> U2 (MP1584, 6.00 V) -> JP2 -> +6V -> servo (J2)
```

| Function | Connection | Notes |
|---|---|---|
| Servo PWM | GLYPH IO10 to J2 | 50 Hz, 500 to 2500 µs, R1 (10 kΩ) pulls it low at boot |
| Servo power | +6 V and GND to J2 | Brown wire to GND |
| Pot feedback | Servo pot wiper to J3, then R2/R3 divider to IO3 | Reads wiper voltage divided by 2 |
| Touch sensor | CAP1203 to GLYPH over Qwiic: SDA IO4, SCL IO5 | I2C address 0x28 |
| Jaw electrodes | CS1 = jaw 1, CS2 = jaw 2, CS3 = palm | 2.2 kΩ series resistor on each line (R4 to R6) |
| 5 V protection | D1 (SMBJ5.0A) across the 5 V rail | |
| Jumpers | JP1 (5 V link), JP2 (6 V wire link) | See bring-up below |

Avoid IO2, IO8, IO9 (boot straps) and IO18, IO19 (USB).

**Servo pot tap:** open the MG995 case and solder a thin wire to the potentiometer wiper. That
wire goes to J3.

> **Never connect USB while JP1 is fitted.** The 5 V rail has no diode back to the USB port, so
> the buck converter would feed power into your computer.

---

## Build steps

1. **Fabricate the parts.** 3D-print both STL plates, laser-cut the DXF from 3 mm acrylic, and
   order the PCB.
2. **Assemble the mechanism.** Fit the claw tips to the carriers (M3 × 25 + nut), seat the
   carriers in the guide plate, and check that all three jaws slide freely.
3. **Fit the servo and cam.** Mount the MG995 in the deck, then fix the cam to the horn with the
   jaws half open. Join the deck to the guide plate and fit the top plate (M3 × 10).
4. **Solder the PCB.** Test-fit the MP1584 modules before soldering, because their hole spacing
   comes from the datasheet.
5. **Power bring-up**
   1. With the GLYPH out, JP1 open and JP2 not linked, apply 24 V.
   2. Trim U1 to 5.00 V and U2 to 6.00 V, then lock the trimmers.
   3. Switch off, fit JP1, solder the JP2 link.
6. **Connect everything.** Plug in the GLYPH, connect the servo and the pot wire, then the
   CAP1203 and the electrodes.
7. **Flash and calibrate** (next section).

### Flashing and calibration

1. Remove JP1, connect USB, then power 24 V. Flash `quadcore_base.ino` (board: ESP32C3 Dev
   Module, USB CDC On Boot: enabled).
2. Open Serial Monitor at 115200 baud, line ending Newline.
3. With the cam disconnected, send `u1500`. Fit the cam with the jaws half open.
4. Step `u` by 50 or less until fully open. Send `p`, and copy `us` and `mv` into `OPEN_US` and
   `OPEN_MV` in `config.h`.
5. Step until the jaws just touch. Send `p`, and copy into `CLOSED_US` and `CLOSED_MV`.
6. Set `CALIBRATED = true` and flash again.

The cam slot has only a few degrees of spare travel past each end, so stop jogging as soon as
the servo buzzes.

### Serial commands

| Command | Action |
|---|---|
| `g` | Grip: close until contact, then hold |
| `o` / `c` | Open / close fully |
| `d40` | Move to a 40 mm opening |
| `u1500` | Raw servo pulse (setup only) |
| `s` | Servo off |
| `p` | Print pulse and pot reading |
| `r` | Recalibrate touch sensor |
| `l` | Toggle logging |

The firmware prints a CSV log at 10 Hz:
`ms,cmd_deg,pos_deg,dia_mm,pot_mv,jaw1,jaw2,palm,d_jaw1,d_jaw2,d_palm,state,width_mm,slips`

---

## How a grip works

1. **Close** slowly (30°/s).
2. **Contact** is detected by a touch on jaw 1 or 2, or when the commanded angle keeps moving
   while the pot barely does (this catches plastic and wood).
3. **Hold:** read the real jaw position, report the width, and command 4° further. The jaws
   cannot get there, so that gap is the grip force.
4. **Slip:** flagged if the jaws creep inward, or a touch signal fades, for 100 ms.
5. **Recover:** close again and squeeze 2° harder, up to 3 times, then report `lost`.

Safety: commands are clamped to the calibrated limits, a stall guard holds position if the jaws
are blocked, and the watchdog plus the PWM pull-down make the servo go limp if the code hangs.

---

## Limitations

- **Force is estimated, not measured.** The commanded-versus-measured angle gap is only a rough
  torque proxy. Nothing is calibrated in newtons yet.
- **Payload is untested.** The servo's rated torque suggests modest loads, but we have no
  measured maximum weight.
- **Slip detection is partial.** A hard, parallel-sided, non-conductive object can slide
  without moving the jaws or changing a touch reading. It is only noticed once it leaves the
  jaws.
- **Release verification is limited.** Touch is only sensed on jaw 1, jaw 2 and the palm. For
  plastic or other non-conductive parts, only the jaw position confirms release.
- **Heat.** Holding a rigid object keeps the servo under load. Check the servo and the 6 V buck
  for heat during long holds.
- **Narrow servo margin.** The cam slot leaves only a few degrees past each end, so wrong
  calibration can drive the servo into a hard stop.
- **Prototype build quality.** Printed and laser-cut parts, hobby servo and a hackathon budget.
  Not rated for industrial duty cycles.