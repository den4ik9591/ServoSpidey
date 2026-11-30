# ServoSpidey 🕷️

A 3D-printed hexapod (6 legs, 18 servos) with an ESP32-S3, animated robot eyes on a round screen,
a sonar "nose", a speaker with a voice, and control from your phone over Wi-Fi.

Built for **Hack Club Fallen** (Maker Faire Shenzhen 2026).

<p>
<img src="Images/photo_2026-11-30_16-38-37.jpg" width="49%">
<img src="Images/photo_2026-11-30_16-39-15.jpg" width="49%">
</p>

<!-- TODO (Denys): write a few lines here in your own words: why you built it, what you learned,
     what was hardest. Add a demo video / GIF link when you have it. -->

---

## What it can do

- **Walk**: forward, back, turn on the spot, strafe sideways, diagonals.2 walking modes RIPPLE and TRIPOD which is faster.
- **Phone control**: it makes its own Wi-Fi network. No app needed, just a web page.
- **Eyes**: two glowing light-blue robot eyes on a 1.28" round screen, with 20 different facesa and animations (happy, angry, scared, love, sleepy, dizzy, surprised, suspicious, confused, star eyes, cry, KO, shy, thinking, wink and more). They can blink, look around, and a little mouth moves when it talks.
- **Sonar reactions**:
  - gets scared and backs away if you get closer than 15 cm
  - follows your hand 
  - waves back if you wave at it twice(your hand has to be quite close to it tho)
  - shows a distance ring on the screen(if youre too close it will get scared and back away)
- **Voice and sounds**: 20 recorded voice clips, a robot speech synthesiser and lots of beeps and tunes.
- **Tricks**: wave, dance, push-ups, twist, look around, stretch, hop, lie down, lie flat with legs stretched out, and a demo mode that shows everything.


<p>
<img src="docs/images/eyes_moods_1.png" width="48%">
<img src="docs/images/eyes_moods_2.png" width="48%">
</p>

---

## Parts list

The full list with quantities, approximate prices and where to buy is in **[BOM.csv](BOM.csv)** (about **$130** in total from AliExpress).

| Qty | Part | Notes |
|---|---|---|
| 1 | ESP32-S3 DevKitC-1 **N16R8** | needs the 8 MB PSRAM for the eye animation |
| 2 | PCA9685 16-channel servo driver | bridge **A0** on the second one so it becomes address 0x41 |
| 18 (+spares) | MG90S servo, **180°, metal gear** |  some sellers ship 360° "continuous" ones that can't be used |
| 1 | GC9A01 1.28" round TFT (240×240, SPI) | the eyes. The glass is fragile, see [Assembly tips](#assembly-tips) |
| 1 | RCWL-1601 ultrasonic sensor | the 3.3 V version of the HC-SR04 |
| 1 | MAX98357A I2S amplifier + small 4–8 Ω speaker | |
| 1 | 2S Li-ion / LiPo battery (7.4 V) | + a small 3-digit voltmeter on the lid to see the battery level |
| 1 | 20 A buck converter, set to **5.0–5.5 V** | servo power. 18 servos pull a lot of current |
| 1 | XL4015 buck converter, set to 5 V | logic power (ESP32 + amp) |
| 2 | 1000 µF capacitor (≥10 V) | one on each PCA9685 V+ terminal |
| 18 | 6 × 2 mm neodymium disc magnets | hold the lid and the sonar pod on. Embedded while printing |
| 1 | Power switch, battery connector, wires, servo extension cables, 7×9 cm protoboard | |
| — | M2 screws | screen and boards |
| — | about 1 kg PLA | PETG optional, only as support interface |

---

## 1. Print the parts

Everything was printed on a Bambu Lab X2D with a 0.4 mm nozzle, **0.20 mm layers, 2 walls, PLA and PETG for support interface**.
There are three ways to get the files:

| Folder | What's in it | When to use it |
|---|---|---|
| [`3mf/`](3mf/) | **Ready-to-print Bambu Studio projects** with all plates, settings, supports and magnet pauses already set up | you have a Bambu printer: open and print |
| [`cad/stl/`](cad/stl/) | STL files | any other slicer |
| [Fusion 360 design (online)](https://a360.co/4kEdamm) | the full Fusion 360 design: view it in your browser or download it | you want to change the design |

### What to print

| Part | Qty | Colour I used | Plate | Settings |
|---|---|---|---|---|
| Coxa bracket (hip) | 6 (3 left + 3 right) | red | `ServoSpidey Legs only.3mf` | gyroid 10–11 %, tree supports |
| Femur (thigh) | 6 (3 left + 3 right) | blue | `ServoSpidey Legs only.3mf` | gyroid 10–11 %, tree supports |
| Tibia (shin / foot) | 6 (3 left + 3 right) | black | `ServoSpidey Legs only.3mf` | gyroid 10–11 %, tree supports |
| Base (bottom plate with the leg mounts) | 1 | grey | `ServoSpidey body and the rest.3mf`, plate 1 | **pause at 2.4 mm** to drop in 8 magnets |
| Top case (honeycomb lid + screen hole) | 1 | grey | plate 2 | printed upside down, **pauses at 2.6 mm and 53.8 mm** |
| Sonar pod lid | 1 | grey | plate 3 | **pause at 23 mm** for 1 magnet |
| Sonar mount | 1 | grey | plate 3 | |
| PCB mount rails | 2 | grey | plate 3 | hold the 7×9 cm protoboard |
| Battery holder straps | 2 | grey | plate 3 | |

- **Magnets:** the 3MF files pause the printer at the right layer. Push a 6 × 2 mm magnet into each pocket (check the polarity matches the other half!), then resume.
- **PETG as support interface:** the multi-colour plates use PETG for the layer where the supports touch the part, so the supports peel off PLA cleanly. You can just use PLA supports if you only have one filament.

---

## 2. Wiring

![wiring](docs/images/wiring.svg)

### Power
```
2S battery ── switch ──┬── buck #1 (5.0–5.5 V) ──> PCA9685 V+ terminals (servo power)
                       └── buck #2 (5.0 V)     ──> ESP32-S3 5V pin, MAX98357A VIN
All grounds connected together.
```
- **Set both bucks with a multimeter BEFORE connecting anything.** 7.4 V straight into the servos or the ESP32 will kill them.
- Put a 1000 µF capacitor across V+ / GND on each PCA9685.
- The PCA9685 **VCC** pin is logic power, so connect it to **3.3 V** from the ESP32. Don't swap VCC and V+.

### ESP32-S3 pins

| Thing | Pin on the module | ESP32-S3 GPIO |
|---|---|---|
| Both PCA9685 | SDA / SCL | **8 / 9** |
| Round screen GC9A01 | SCL / SDA / DC / CS / RST | **12 / 11 / 13 / 10 / 14** (VCC → 3.3 V) |
| Sonar RCWL-1601 | TRIG / ECHO | **4 / 5** (VCC → 3.3 V) |
| Amp MAX98357A | BCLK / LRC / DIN | **15 / 16 / 17** (VIN → 5 V) |

 Don't use GPIO **0, 3, 45, 46**. They're boot strapping pins, and a short on them makes the board boot-loop.
GPIO **35, 36, 37** are taken by the PSRAM.

### Servo channels

Right legs are on the first PCA9685 (0x40), left legs on the second (0x41, A0 bridged).
Each leg uses 3 pins in a row: coxa (hip), femur (thigh), tibia (shin).

| Leg | Board | Coxa | Femur | Tibia |
|---|---|---|---|---|
| Front right (fr) | 0x40 | 0 | 1 | 2 |
| Middle right (mr) | 0x40 | 4 | 5 | 6 |
| Back right (rr / br) | 0x40 | 8 | 9 | 10 |
| Back left (rl / bl) | 0x41 | 0 | 1 | 2 |
| Middle left (ml) | 0x41 | 4 | 5 | 6 |
| Front left (fl) | 0x41 | 8 | 9 | 10 |

In the code the second board's pins are numbered 16–31, so back-left is 16/17/18 and so on.

---

## 3. Software setup (Arduino IDE)

1. Install **Arduino IDE 2** and the **esp32** boards package by Espressif (version **3.3.12**).
2. Install these libraries (Library Manager):
   - Adafruit PWM Servo Driver Library
   - Adafruit GFX Library
   - Adafruit GC9A01A
   - ESP8266SAM *and* ESP8266Audio (both by Earle Philhower). These are for the speech.
3. **Fix for ESP8266SAM on new compilers:** open `Documents/Arduino/libraries/ESP8266SAM/src/sam.c`, find line 67 (`int SAMMain();`) and put `//` in front of it. Without this you get "conflicting types for SAMMain" but you might not need to do this tho.
4. Tools menu:
   - Board: **ESP32S3 Dev Module**
   - USB CDC On Boot: **Disabled**
   - PSRAM: **OPI PSRAM**
   - Flash Size: **16MB (128Mb)**
   - Partition Scheme: **16M Flash (3MB APP/9.9MB FATFS)** (the sketch is too big for the default)
   - Port: the **COM / UART** port of the board
5. Open `firmware/servospidey/servospidey.ino` and upload. Keep `clips.h` and `clips.cpp` in the same folder.

**Slow compiling?** ESP8266Audio has about 200 source files. On Windows, add Windows Defender exclusions for your Arduino folders. The first build is slow and later builds are much faster.

### Test tools (`firmware/tools/`)
Upload these one at a time while you build, before the main firmware:

| Sketch | What it's for |
|---|---|
| `i2c_scanner` | check both servo boards are found: you should see **0x40, 0x41** (and 0x70, which is normal) |
| `leg_builder` | puts servos at exact angles while you screw the legs together. Type `build` for the build pose, `find 9` to wiggle one channel |
| `eye_sonar_test` | tests the screen and the sonar together |
| `speaker_test` | tests the amp: type `beep`, `tune`, `siren` |

---

## 4. Build and calibrate the legs

1. Upload `leg_builder` and type `build`. Every servo goes to **90°**.
2. Attach the horns and parts so that at 90/90/90:
   - **coxa** points straight out from the body
   - **femur** is level (horizontal)
   - **tibia** points 90 deg down from femur
3. Upload the main firmware and type `p0`. All joints go to 90° again. If a joint is a few degrees off, change its **trim** in the `CAL` table at the top of the code (e.g. `+5` or `-5`).
4. If a joint moves the **wrong way**, flip its **dir** (`+1` <-> `-1`). The left side is already mirrored (`-1`).
5. Leg lengths are at the top of the code (`COXA_LEN`, `FEMUR_LEN`, `TIBIA_LEN`). If you change the leg design, measure yours from the joint centres. The tibia length is measured from the knee screw to the foot tip.

Test new things with the robot **lifted off the table** first. A servo that's stalled against something gets hot fast.

---

## 5. Play with it

**Phone:** join the Wi-Fi **`ServoSpidey`** (password **`spidey123`**) and open **http://192.168.4.1**.
Buttons for walking, tricks, moods and sounds.

**Serial Monitor** (115200 baud, "New Line"). Some commands:

| Command | What it does |
|---|---|
| `stand` / `sit` | stand up / sit down |
| `w` `b` `l` `r` | walk forward / back, turn left / right |
| `sl` `sr` | crab-walk sideways |
| `x` | stop |
| `wave` `wave2` | wave one leg / both front legs |
| `dance` `pushup` `twist` `look` `stretch` `hop` | tricks |
| `lay` / `flat` | lie down with legs folded / lies flat with legs stretched out |
| `follow` | follows your hand with the sonar |
| `auto` | walks around on its own and avoids obstacles |
| `demo` | about 90 second show of everything |
| `eye happy` | set a mood (`eye` + normal, happy, angry, scared, sad, love, sleepy, dizzy, surprised, suspicious, confused, stars, bored, cry, ko, shy, think, wink…) |
| `say hello` / `clip hello` / `speak any text` | sounds, voice clips, speech |
| `vol 0-10`, `mute`, `unmute` | volume |
| `gait ripple` / `gait tripod`, `speed 1-3`, `height 80`, `out 70` | movement settings |
| `relax` | all servos limp |

The full list is at the top of `servospidey.ino`.

---

## Assembly tips

- **Screen glass breaks easily.** I cracked two. Don't clamp the glass: put foam tape between the screen and the case and only tighten the screws until they're snug.
- If the robot goes limp after a few steps, the servo power supply is dipping. Use a stronger buck and thicker wires, and check the capacitors.
- If one side doesn't move, check that board's V+ power and that A0 is bridged on the second PCA9685.
- The ripple gait keeps 4–5 feet on the ground, which is much easier on MG90S servos than tripod.

---

## Build photos

<p>
<img src="Images/photo_2026-11-30_16-38-34.jpg" width="32%">
<img src="Images/photo_2026-11-30_16-36-14.jpg" width="32%">
<img src="Images/photo_2026-11-30_16-38-36.jpg" width="32%">
</p>
<p>
<img src="Images/photo_2026-11-30_16-38-33.jpg" width="32%">
<img src="Images/photo_2026-11-30_16-39-01.jpg" width="32%">
<img src="Images/photo_2026-11-30_16-35-53.jpg" width="32%">
</p>

<sub>Top view · inside: ESP32-S3 on the protoboard with both PCA9685s · servo wiring · power: 20 A buck, XL4015 and the amp · back of the protoboard · the custom PCB V2 render (not built yet)</sub>

## Repo layout

```
firmware/servospidey/   main firmware (servospidey.ino + voice clips)
firmware/tools/         test sketches used while building
hardware/pcb-v2/        custom main board (KiCad + JLCPCB files) - designed, NOT built/tested yet
3mf/                    ready-to-print Bambu Studio projects (plates, settings, magnet pauses)
cad/stl/                STL files for any slicer
BOM.csv                 full parts list with prices and links
Images/                 photos of the build
docs/images/            wiring diagram and eye mock-ups
```

## Custom PCB (optional, untested)

[`hardware/pcb-v2/`](hardware/pcb-v2/) has a KiCad board that puts the ESP32-S3, both PCA9685s, 18 servo headers and all the connectors on one 90×70 mm PCB.
**It hasn't been ordered or tested yet.** The robot in the photos is wired with modules on a protoboard.

## Credits

- Speech: [ESP8266SAM](https://github.com/earlephilhower/ESP8266SAM) by Earle Philhower (a port of the classic SAM speech synth)
- Voice clips generated with [Kokoro TTS](https://github.com/hexgrad/kokoro)
- Adafruit PWM Servo Driver, GFX and GC9A01A libraries

## Licence

Code: MIT (see [LICENSE](LICENSE)).
