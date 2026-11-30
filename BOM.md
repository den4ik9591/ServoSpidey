# ServoSpidey – Bill of Materials

Approximate AliExpress prices (Nov 2026). Spreadsheet version: [BOM.csv](BOM.csv).

| Category | Item | Qty | Used for | Approx. price each | Approx. total | Buy |
|---|---|---|---|---|---|---|
| Electronics | ESP32-S3 DevKitC-1 N16R8 (16 MB flash / 8 MB PSRAM) | 1 | Main controller - walking maths + eye animation + Wi-Fi | $8.00 | $8.00 | [AliExpress](https://www.aliexpress.com/w/wholesale-esp32-s3-n16r8.html) |
| Electronics | PCA9685 16-channel PWM servo driver | 2 | Drives the 18 servos (0x40 right legs / 0x41 left legs) | $3.00 | $6.00 | [AliExpress](https://www.aliexpress.com/w/wholesale-pca9685.html) |
| Electronics | MG90S metal-gear micro servo (180 degree) | 20 | 18 for the legs + 2 spares | $2.00 | $40.00 | [AliExpress](https://www.aliexpress.com/w/wholesale-mg90s-servo.html) |
| Electronics | GC9A01 1.28in round TFT 240x240 (SPI) | 1 | The eyes | $4.00 | $4.00 | [AliExpress](https://www.aliexpress.com/w/wholesale-gc9a01.html) |
| Electronics | RCWL-1601 ultrasonic sensor (3.3 V HC-SR04) | 1 | Sonar - scared / follow / wave detection | $1.50 | $1.50 | [AliExpress](https://www.aliexpress.com/w/wholesale-rcwl-1601.html) |
| Electronics | MAX98357A I2S amplifier | 1 | Speaker amp for voice and sounds | $2.00 | $2.00 | [AliExpress](https://www.aliexpress.com/w/wholesale-max98357a.html) |
| Electronics | Small speaker 4-8 ohm 2-3 W | 1 | Voice and sounds | $1.50 | $1.50 | [AliExpress](https://www.aliexpress.com/w/wholesale-small-speaker-4ohm-3w.html) |
| Power | Buck converter 20 A / 300 W (set to 5.0-5.5 V) | 1 | Servo power (PCA9685 V+) | $8.00 | $8.00 | [AliExpress](https://www.aliexpress.com/w/wholesale-20a-buck-converter.html) |
| Power | XL4015 5 A buck converter (set to 5.0 V) | 1 | Logic power - ESP32 + amp | $2.50 | $2.50 | [AliExpress](https://www.aliexpress.com/w/wholesale-xl4015.html) |
| Power | 2S 7.4 V Li-ion / LiPo battery | 1 | Main battery | $15.00 | $15.00 | [AliExpress](https://www.aliexpress.com/w/wholesale-2s-7.4v-battery.html) |
| Power | Mini 3-digit voltmeter (0.28in) | 1 | Battery voltage display on the lid | $1.00 | $1.00 | [AliExpress](https://www.aliexpress.com/w/wholesale-mini-voltmeter-0.28.html) |
| Power | Power switch (10 A+) | 1 | Main on/off | $1.00 | $1.00 | [AliExpress](https://www.aliexpress.com/w/wholesale-rocker-switch-10a.html) |
| Power | Battery connector pair (T-plug / XT60) | 1 | Battery to robot | $1.00 | $1.00 | [AliExpress](https://www.aliexpress.com/w/wholesale-xt60-connector.html) |
| Power | 1000 uF 10 V electrolytic capacitor | 2 | One across each PCA9685 V+ terminal | $0.20 | $0.40 | [AliExpress](https://www.aliexpress.com/w/wholesale-1000uf-10v-capacitor.html) |
| Wiring | 7x9 cm double-sided protoboard | 1 | Carrier board for the ESP32 and connectors | $1.00 | $1.00 | [AliExpress](https://www.aliexpress.com/w/wholesale-7x9-pcb-prototype.html) |
| Wiring | Servo extension cables | 12 | Reaching the servos from the boards | $0.30 | $3.60 | [AliExpress](https://www.aliexpress.com/w/wholesale-servo-extension-cable.html) |
| Wiring | Dupont / ribbon jumper wires (set) | 1 | Signal wiring | $3.00 | $3.00 | [AliExpress](https://www.aliexpress.com/w/wholesale-dupont-wire.html) |
| Wiring | Silicone wire 18 AWG red + black (1 m each) | 1 | Battery and servo power | $2.00 | $2.00 | [AliExpress](https://www.aliexpress.com/w/wholesale-18awg-silicone-wire.html) |
| Wiring | 2-pin screw terminals | 4 | Power connections on the protoboard | $0.10 | $0.40 | [AliExpress](https://www.aliexpress.com/w/wholesale-screw-terminal-2-pin.html) |
| Mechanical | Neodymium disc magnets 6 x 2 mm | 18 | Lid (8 + 8) and sonar pod (1 + 1) - embedded during printing | $0.06 | $1.08 | [AliExpress](https://www.aliexpress.com/w/wholesale-6x2mm-magnet.html) |
| Mechanical | M2 screw assortment | 1 | Screen and board mounting | $4.00 | $4.00 | [AliExpress](https://www.aliexpress.com/w/wholesale-m2-screw-set.html) |
| Mechanical | Velcro cable ties | 1 | Cable management | $2.00 | $2.00 | [AliExpress](https://www.aliexpress.com/w/wholesale-velcro-cable-tie.html) |
| Filament | PLA (grey + black + red + blue) | 1 | All printed parts (~1 kg total) | $15.00 | $15.00 | [AliExpress](https://www.aliexpress.com/w/wholesale-pla-filament.html) |
| Filament | PETG (optional) | 1 | Only used as support interface (it peels cleanly off PLA) | — | — | — |

**Total: about $128**

Links go to AliExpress search results. Pick a seller with good reviews, and for the servos make sure they are **180°** MG90S, not 360° "continuous rotation".
