# ServoSpidey – Bill of Materials

**These are the prices I paid when I placed my order on AliExpress (November 2026).** Prices change often, and AliExpress sometimes has deals for new shoppers, so yours may be different.
USD prices are converted at about 1 GBP = 1.33 USD. Spreadsheet version: [BOM.csv](BOM.csv).

| Category | Item | Option | Qty | Used for | Paid (GBP) | Paid (USD) | Link |
|---|---|---|---|---|---|---|---|
| Electronics | ESP32-S3 DevKitC-1 | N16R8, headers soldered | 1 | Main controller - walking maths, eye animation, Wi-Fi | £4.90 | $6.52 | [AliExpress](https://www.aliexpress.com/item/1005012092039320.html) |
| Electronics | PCA9685 16-channel servo driver | 2pcs pack | 1 | Drives the 18 servos (0x40 right legs / 0x41 left legs) | £5.80 | $7.71 | [AliExpress](https://www.aliexpress.com/item/1005008070158266.html) |
| Electronics | MG90S metal-gear servo | 5pcs, 180 degree | 4 | 18 for the legs + 2 spares | £25.87 | $34.41 | [AliExpress](https://www.aliexpress.com/item/1005008626768357.html) |
| Electronics | GC9A01 1.28in round screen (240x240) | 1pc | 1 | The eyes | £3.05 | $4.06 | [AliExpress](https://www.aliexpress.com/item/1005009766462228.html) |
| Electronics | RCWL-1601 ultrasonic sensor | 1pc | 1 | Sonar - scared / follow / wave detection | £2.60 | $3.46 | [AliExpress](https://www.aliexpress.com/item/1005011809957655.html) |
| Electronics | MAX98357A I2S amplifier | 1pc | 1 | Speaker amp | £1.22 | $1.62 | [AliExpress](https://www.aliexpress.com/item/1005007629020891.html) |
| Electronics | Speaker | 4 ohm 3 W | 1 | Voice and sounds | £1.07 | $1.42 | [AliExpress](https://www.aliexpress.com/item/1005008626624201.html) |
| Power | Buck converter (servo power) | 20 A | 1 | PCA9685 V+, set to 5.0-6.0 V | £5.89 | $7.83 | [AliExpress](https://www.aliexpress.com/item/1005001711248152.html) |
| Power | XL4015 buck converter (logic power) | 5 A step-down | 1 | ESP32 + amp, set to 5.0 V | £0.83 | $1.10 | [AliExpress](https://www.aliexpress.com/item/1005012741976007.html) |
| Power | Mini voltmeter | 0.28in | 1 | Battery voltage on the lid | £1.03 | $1.37 | [AliExpress](https://www.aliexpress.com/item/1005006761200734.html) |
| Power | Rocker switch | 15 A | 1 | Main on/off | £0.89 | $1.18 | [AliExpress](https://www.aliexpress.com/item/4000851590788.html) |
| Power | Electrolytic capacitors | 1000 uF 10 V, 40pcs | 1 | One across each PCA9685 V+ | £2.93 | $3.90 | [AliExpress](https://www.aliexpress.com/item/1005011811368397.html) |
| Wiring | Protoboard | 7x9 cm, 5pcs | 1 | Carrier board for the ESP32 and connectors | £3.53 | $4.69 | [AliExpress](https://www.aliexpress.com/item/1005007977006793.html) |
| Wiring | Screw terminals | 2-pin, 10pcs | 1 | Power connections | £1.01 | $1.34 | [AliExpress](https://www.aliexpress.com/item/1005008981702999.html) |
| Wiring | Pin headers | male + female set | 1 | Connectors on the protoboard | £2.37 | $3.15 | [AliExpress](https://www.aliexpress.com/item/1005010347602299.html) |
| Wiring | Dupont jumper wires | 3 kinds, 120 wires | 1 | Signal wiring | £2.27 | $3.02 | [AliExpress](https://www.aliexpress.com/item/4000204858217.html) |
| Wiring | Silicone wire | 18 AWG, 5 m | 1 | Battery and servo power | £3.01 | $4.00 | [AliExpress](https://www.aliexpress.com/item/1005006250522147.html) |
| Mechanical | Neodymium magnets | 6x2 mm, 50pcs | 1 | Lid (8+8) and sonar pod (1+1), embedded while printing | £2.80 | $3.72 | [AliExpress](https://www.aliexpress.com/item/1005011993096142.html) |
| Power | 2S 7.4 V Li-ion / LiPo battery | — | 1 | Main battery | — | — | — |
| Mechanical | M2,M2.5 set screws and heat inserts | — | 1 | Screen and board mounting | — | — | — |
| Mechanical | Velcro cable ties | — | 1 | Cable management | — | — | — |
| Filament | PLA | about 440 g for all printed parts | 1 | All printed parts | — | — | — |
| Filament | PETG (optional) | — | 1 | Only used as support interface | — | — | — |

**Total paid: £71.07 (about $94.52)**, not including the battery, screws, cable ties and filament.

Tips: make sure the servos are **180°** MG90S (not 360° "continuous rotation"), and the ESP32-S3 is the **N16R8** version (it needs the PSRAM for the eyes).
