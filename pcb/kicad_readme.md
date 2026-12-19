# Quadcore carrier PCB

Controller and power board for the Quadcore 3-jaw gripper. It carries the GLYPH C3 (ESP32-C3),
two buck converters, the servo connector, the servo-pot feedback divider and the capacitive-touch
connections.

<p align="center">
  <img src="../img/pcb_1.jpeg" alt="Quadcore carrier PCB, view 1" width="360">
  <img src="../img/pcb_2.jpeg" alt="Quadcore carrier PCB, view 2" width="360">
</p>

---

## Summary

| Parameter | Value |
|---|---|
| Size | 90 × 56 mm, outer corners chamfered (12 mm) |
| Stack-up | 2 layers, 1.6 mm FR4, 1 oz copper, HASL |
| Mounting | 4 × M3 holes (H1 to H4) on 8 mm standoffs, tied to GND |
| Track widths | 24 V: 1.2 mm · 5 V: 1.2 mm · 6 V servo: 1.5 mm · signals: 0.4 mm |
| Ground | Solid pour on both layers, 21 stitching vias |
| Fabrication rules | LionCircuits: ≥ 0.254 mm track and gap, ≥ 0.356 mm drill, ≥ 0.71 mm via |

The board mounts on the servo deck, so it must clear the deck pillars and the rim. That is why
it is 90 × 56 mm with chamfered corners.

## Power path

```mermaid
flowchart LR
    DC[24 V adapter<br/>panel jack] --> J1[J1 screw terminal]
    J1 --> C1[C1 220 µF]
    C1 --> U1[U1 MP1584<br/>5.00 V]
    C1 --> U2[U2 MP1584<br/>6.00 V]
    U1 --> JP1[JP1 jumper] --> V5[+5V: C2, D1 TVS,<br/>GLYPH VBUS]
    U2 --> JP2[JP2 wire link] --> V6[+6V: C3,<br/>J2 servo]
```

- **Separate rails.** The servo can draw about 2 A at stall. Its own buck keeps motor noise off
  the ESP32 supply.
- **JP1** is a removable jumper. Open it to trim U1 and to program over USB.
- **JP2** is a soldered wire link. Fit it once U2 is trimmed to 6.00 V.
- **D1** (SMBJ5.0A) clamps spikes on the 5 V rail only.

> **Remove JP1 before plugging in USB.** The 5 V rail has no diode back to the USB port, so the
> buck would feed power into your computer.

## Parts on the board

| Ref | Part | Function |
|---|---|---|
| J1 | 2-pin screw terminal, 5.08 mm | 24 V input |
| C1, C2, C3 | 220 µF 50 V | Bulk capacitance on 24 V, 5 V and 6 V |
| U1, U2 | Mini MP1584 (HW-113) on header pins | 5.00 V and 6.00 V bucks |
| U3 | GLYPH C3 in 1×16 + 1×12 sockets | Controller |
| D1 | SMBJ5.0A | TVS on 5 V |
| JP1, JP2 | 2-pin header / wire link | Rail links |
| J2 | 1×3 male header | MG995 servo: GND, +6V, PWM |
| J3 | 1×1 header | Servo pot wiper input |
| R1 | 10 kΩ | PWM pull-down |
| R2, R3 | 10 kΩ / 10 kΩ | Pot divider to IO3 |
| J4 | 1×3 header | CS1 to CS3 from the CAP1203 |
| R4 to R6 | 2.2 kΩ | Series resistors on the touch lines |
| J5 | 1×3 header | To the jaw 1, jaw 2 and palm electrodes |
| H1 to H4 | M3 pads | Mounting, tied to GND |

## Pin map

| Function | GPIO | Notes |
|---|---|---|
| Servo PWM | IO10 | 50 Hz, 500 to 2500 µs pulse. R1 holds it low at boot. |
| Pot feedback | IO3 (ADC1 ch3) | Wiper voltage ÷ 2. Linear range about 0.1 to 2.5 V at 11 dB attenuation. |
| I²C SDA / SCL | IO4 / IO5 | Qwiic port to the CAP1203 (3.3 V, board pull-ups) |
| Avoid | IO2, IO8, IO9 | Boot-strap pins |
| Avoid | IO18, IO19 | USB |

## Layout

| Area | Contents |
|---|---|
| Top edge | J1, C1, then U1 and U2 side by side; the touch block (J4, R4 to R6, J5) sits between them |
| Bottom-left | The GLYPH, USB-C toward the left edge. No copper pour under the antenna end. |
| Left | C2 and D1 (5 V filtering and protection) |
| Right | JP2, C3, J2 servo header, plus R1, J3, R2 and R3 |
| Bottom layer | Almost entirely ground; only the PWM track crosses it |

## Verification status

| Check | Result |
|---|---|
| Netlist vs schematic (15 nets) | No opens, no shorts |
| Minimum copper gap | 0.297 mm (limit 0.254) |
| Drill holes vs pads in the Gerbers | 99 / 99 match |
| Servo voltage under load (simulated with real wiring) | ≥ 5.81 V |
| ESP32 3.3 V during Wi-Fi bursts (simulated) | ≥ 3.17 V |
| 6 V track temperature rise at stall | +2.7 °C |
| MP1584 hole spacing | **Unverified.** Datasheet values; test-fit the module before soldering. |

## Bring-up

1. With the GLYPH out, JP1 open and JP2 not linked, apply 24 V. Trim U1 to 5.00 V and U2 to
   6.00 V, then lock both trimmers. Use a multimeter.
2. Switch 24 V off. Fit JP1 and solder the JP2 link.
3. Plug in the GLYPH and flash the firmware (JP1 removed, see below).
4. Connect the servo (brown wire to GND), then the CAP1203 and the electrodes.
5. Run calibration, then a full grip-and-release cycle.

### Programming

1. **Remove JP1.**
2. Plug in USB-C and flash. The servo still works during this, because U2 powers it from 24 V
   and the grounds are shared through the GLYPH.
3. Unplug USB, then refit JP1. The firmware is stored in flash.

Use a USB-C **data** cable. Power-only cables cannot flash the board.

## Servo pot tap

The servo's internal potentiometer replaces a current sensor. Open the MG995 case and solder a
thin wire to the pot wiper, then connect it to J3. The R2/R3 divider halves the voltage so the
ADC stays within range.

## Notes and limitations

- The MP1584 footprint uses datasheet hole spacing, which has not been checked against a real
  module. Test-fit one before soldering.
- There is no reverse-polarity protection on the 24 V input. Check the adapter polarity before
  connecting.
- The servo must never be stalled for more than about a second. At stall the MG995 draws about
  2 A and U2 can overheat.
- The 6 V rail was verified by simulation and thermal estimate, not yet with a measured stall
  test on the finished board.