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
  <img src="img/mujoco_1.jpeg" alt="Franka Emika arm in MuJoCo about to pick an object" width="720">
</p>

<p align="center">
  <video src="img/mujoco_2.mp4" controls muted loop width="720"></video>
  <br>
  <em>Full pick-and-place sequence. If the video does not play, open <a href="img/mujoco_2.mp4">img/mujoco_2.mp4</a>.</em>
</p>

The simulation shows the intended use: the arm approaches, the gripper closes until it meets the
object, holds it, moves it, and releases it.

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

## Repository layout

```
.
├── README.md
├── img/
│   ├── mujoco_1.jpeg
│   └── mujoco_2.mp4
├── cad/
│   ├── ALL_LASER_PARTS_3mm_acrylic_cam_and_top_plate.dxf
│   ├── PLATE_A_deck_plus_3_carriers.stl
│   └── PLATE_B_guide_plus_3_claw_tips.stl
└── pcb/
     |__    Quadcore.kicad_pcb
     |__    Quadcore.kicad_pro
     |__    Quadcore.kicad_sch
  
```
