# Bill of materials — Quadcore

Team budget ₹5,000. Everything below was bought from the hackathon shop.

| Group | Component | SKU | Qty | Unit (₹) | Total (₹) | Purpose |
|---|---|---|---|---|---|---|
| Actuator | Tower Pro MG995 servo | GEA005 | 1 | 499 | 499 | Drives the scroll cam |
| Bearing | 628ZZ bearing, 8 × 24 × 8 mm | GEH032 | 1 | 129 | 129 | Supports the cam hub |
| MCU | GLYPH C3 (ESP32-C3) | HH4-GD001 | 1 | 499 | 499 | Main controller |
| Touch | G-Sense CAP1203 touch module | HH4-GS004 | 1 | 299 | 299 | Jaw 1, jaw 2, palm contact sensing |
| Touch | GLink 150 mm Qwiic cable | HH4-GA005 | 1 | 99 | 99 | I2C link to CAP1203 |
| Power | 24 V 2 A DC adapter | GEP020 | 1 | 499 | 499 | Main supply |
| Power | Panel-mount DC jack | Connectors | 1 | 49 | 49 | Barrel power input |
| Power | 2-pin screw terminal, 5.01 mm | Connectors | 1 | 29 | 29 | PCB power entry (J1) |
| Power | Mini MP1584 buck (HW-113) | Power | 2 | 199 | 398 | 5.00 V logic and 6.00 V servo rails |
| Passives | 220 µF 50 V capacitor | GEE022 | 3 | 29 | 87 | Bulk capacitance on 24 V, 5 V, 6 V |
| Passives | SMBJ5.0A TVS diode | GEE066 | 1 | 31 | 31 | Clamps spikes on the 5 V rail |
| Passives | 10 kΩ resistors, pack of 10 | GEE045 | 1 | 20 | 20 | PWM pull-down, pot divider |
| Passives | 2.2 kΩ resistors, pack of 10 | GEE042 | 1 | 20 | 20 | Series resistors on touch lines |
| PCB & wire | 2×40 male pin header | GEC035 | 1 | 44 | 44 | Headers for GLYPH, CAP1203, servo |
| PCB & wire | Female pin header | GEC024 | 2 | 24 | 48 | Sockets for GLYPH and modules |
| PCB & wire | Female-to-female jumpers, 20 | GEC023 | 1 | 59 | 59 | Testing, JP1 link |
| PCB & wire | Red hookup wire, 1 m | GEC040 | 1 | 20 | 20 | Power bus, jaw electrodes |
| PCB & wire | Black hookup wire, 1 m | GEC043 | 1 | 20 | 20 | Ground |
| PCB & wire | Zero board PCB, 4.5 × 5 cm | HH4-GZ021 | 2 | 29 | 58 | Prototyping and spare |
| Consumables | 1-inch insulation tape | GEH049 | 1 | 49 | 49 | Insulation over the jaw electrodes |
| Consumables | Nylon cable ties, 2.5 × 100 mm | GEH033 | 6 | 5 | 30 | Cable strain relief |
| Hardware | M3 × 25 mm screw | GEH008 | 6 | 10 | 60 | Claw tips to carriers |
| Hardware | M3 × 6 mm Phillips screw | GEH018 | 12 | 6 | 72 | Servo ears, PCB standoffs |
| Hardware | M3 brass heat inserts, 5 mm | GEH005 | 6 | 6 | 36 | Threads in printed parts |
| Hardware | M3 hex nut | GEH019 | 10 | 4 | 40 | With the 25 mm screws |
| Hardware | M3 washer | GEH020 | 10 | 4 | 40 | Protects printed faces |
| Hardware | M3 standoff, 8 mm | GEH012 | 4 | 16 | 64 | PCB mounting |
| Tool | Phillips / slotted screwdriver | GEH041 | 1 | 149 | 149 | Driving M3 screws |
| | **Total spent** | | | | **₹3,447** | **₹1,553 left of ₹5,000** |

**Not used:** the current sensor (GES026) was out of stock. The servo's internal pot replaces it
(see the Wiring section of the [README](README.md)).

**Not in the shop list, source separately:**

| Item | Why |
|---|---|
| M3 × 10 mm screws, about 25 | The deck-to-guide, top-plate and cam-to-horn joints need this length |
| USB-C **data** cable | The shop's USB-C cable is power only and cannot flash the board |
| 3D printing of the two STL plates | Mechanism parts |
| 3 mm acrylic laser cutting of the DXF | Cam and top plate |
| Custom carrier PCB (LionCircuits) | 90 × 56 mm, 2 layers |
