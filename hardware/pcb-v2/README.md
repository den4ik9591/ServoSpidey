# ServoSpidey main board V2 (KiCad)

> ⚠️ **Designed but not ordered or tested yet.** The robot in the photos uses modules on a protoboard. Check everything before ordering.

90 × 70 mm, 2-layer. Same size as the 7×9 protoboard, so it slides into the existing PCB rails in the body.

## What's on it
- ESP32-S3-WROOM-1 **N16R8** module, USB-C (native USB), BOOT + RESET buttons, power + status LEDs
- 2× PCA9685: U2 = 0x40 (right legs), U4 = 0x41 (left legs, A0 tied to 3V3)
- **18 leg servo headers + 2 spare**, with 220 Ω protection resistors on every signal. The servo order is the same as now: FR ch 0-2, MR 4-6, RR 8-10, FL 16-18, ML 20-22, RL 24-26, spares ch 12 and 28.
- 2× 1000 µF bulk caps on the servo rail
- AMS1117 3.3 V regulator. Logic power comes from USB **or** from the servo rail (diode-OR), so the XL4015 isn't needed any more.
- Headers: screen (GC9A01), sonar (RCWL-1601), MPU6050, speaker amp (MAX98357), mic (INMP441), expansion (IO41, IO42, TX0, RX0)
- Battery sense on IO1 (100k / 22k divider → multiply the reading by 5.55)

## Pin map (ESP32-S3)
| Function | GPIO |
|---|---|
| I2C SDA / SCL (PCAs + MPU) | 8 / 9 |
| Servo enable (PCA OE, active LOW) | 6 |
| Screen SCL / SDA / DC / CS / RST | 12 / 11 / 13 / 10 / 14 |
| Sonar TRIG / ECHO | 4 / 5 |
| Battery sense | 1 |
| Status LED | 2 |
| MPU INT | 21 |
| Amp BCLK / LRC / DIN | 15 / 16 / 17 |
| Mic SCK / WS / SD | 38 / 39 / 40 |
| Expansion | 41, 42, TX0, RX0 |

## Wiring
- Battery → rocker switch → 20 A buck (set to 5.5 V **before** connecting).
- Buck output → **J3 and J4** (one 18 AWG pair to each, + to the square pad).
- Battery (after the switch) → **J2** (thin wires; used for battery sensing, and the voltmeter can share it).

## Firmware changes needed
1. Servos stay limp until the code pulls **IO6 LOW**: `pinMode(6, OUTPUT); digitalWrite(6, LOW);`
2. The battery factor is now **5.55** (was 100k/33k on the protoboard).
3. To use Serial over the USB-C port: Tools → **USB CDC On Boot: Enabled**.
Everything else (servo channels, screen, sonar, I2C) is unchanged.

## Ordering at JLCPCB
1. Upload `gerbers/ServoSpidey-V2-gerbers.zip`. Use 2 layers, 1.6 mm, HASL lead-free. 2 oz copper is optional but helps with servo current.
2. Turn on PCB Assembly (top side), then upload `ServoSpidey-V2_BOM.csv` and `ServoSpidey-V2_CPL.csv`.
3. **Check the part rotations in JLC's preview**, especially U1 (ESP32), U2/U4, U3 and J1. Fix any that look wrong in their tool.
4. Hand-solder the through-hole parts listed in `hand-solder-parts.csv` (headers, 1000 µF caps, wire pads).

## Known limitations
- No mounting holes: the board is held by the rails. Add holes in the PCB editor if you want screws.
- Servo headers sit at 2.54 mm pitch side by side, so DRC shows courtyard overlaps. That's normal, like a PCA module.
- The USB data pins use 0.15 mm tracks / 0.175 mm gaps at the connector (fine for JLC's 0.127 mm limit).
- Check the screen header pin order matches your GC9A01 module before soldering (VCC GND SCL SDA DC CS RST).
