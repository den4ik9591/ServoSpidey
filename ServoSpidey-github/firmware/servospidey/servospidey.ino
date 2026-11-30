// ServoSpidey HEXAPOD - stand / sit / walk (ripple + tripod) / turn / strafe / wave + phone control
// ESP32-S3 (SDA 8, SCL 9) + 2x PCA9685 (0x40 = ch 0-15, 0x41 = ch 16-31)
// Serial Monitor 115200 "New Line"  |  Phone: Wi-Fi "ServoSpidey" / "spidey123" -> http://192.168.4.1
//
// COMMANDS (Serial or phone)
//   stand          stand up (safe sequence from lying: lift legs, tuck feet, then rise slowly)
//   sit            lower the body to the floor, fold legs, then relax
//   w / b          walk forward / backward          l / r    turn left / right on the spot
//   sl / sr        strafe (crab walk) left / right  x        stop walking (finishes the step)
//   wl / wr        walk diagonally forward-left / forward-right
//   bl / br        walk diagonally back-left / back-right
//   wave           lean back + front-right leg waves hi   wave2   lean back + BOTH front legs wave
//   lay            lie down with the legs tucked in (holds the pose, 'stand' gets up)
//   dance pushup twist look stretch     body tricks (any new command stops a trick)
//   say <name>     play a sound (say ? lists them)   mute / unmute   vol 0-10
//   speak <text>   robot voice says anything   voice robot|sam|et|elf|stuffy|oldlady   talk on|off
//   clip <name>    play a recorded clip   clips   list them
//   eye <mood>     normal happy angry scared sad love sleepy sleep dizzy off wink
//                  surprised suspicious confused stars bored cry ko shy think
//   eye fx         scanlines + glitches on/off     eye boot   replay power-on     eye glitch   glitch now
//   scared on|off  back away when something gets closer than 15 cm (on by default)
//   auto           walk around alone, turn away from obstacles (sonar)   dist   print sonar distance
//   gait ripple    4-5 feet always down (DEFAULT - easy on the MG90S femurs)
//   gait tripod    3 feet down - faster but ~2x femur load
//   speed 1/2/3    slow / normal / fast           height 80   body height (foot depth, mm)
//   j fr femur 110 move one joint (test)          relax / off  all limp
//   hop (jump)     fake jump: crouch, spring up, bounce (x2)
//   follow         follows your hand (~20 cm) with the sonar      demo   ~90 s show of everything
//   breathe on|off body gently breathes while standing   wavesee on|off   wave twice at it -> it waves back
//   flat           lie on the belly with all legs stretched out (stand gets up again)
//   out <mm>       how far out the feet stand (70 default, smaller = tibias more in)   out +5 / out -5
//   p              print status                    p0   all joints to 90 (calibration check)
//
// SAFETY: starts LIMP. Auto-relaxes only when SITTING (never while standing - it would collapse).

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <WiFi.h>
#include <WebServer.h>
#include <esp_system.h>
#include <ESP_I2S.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_GC9A01A.h>
#include <ESP8266SAM.h>      // Library Manager: "ESP8266SAM" + "ESP8266Audio" (both by Earle Philhower)
#include "clips.h"           // recorded voice clips (generated file, same folder)
int pcaDips = 0;

// ================================= SETTINGS =================================
// ---- leg geometry (mm), measured in Fusion ----
// V2 legs: coxa/femur from Fusion. TIBIA = straight line from the knee screw to the foot tip -> MEASURE yours!
const float COXA_LEN = 26.9, FEMUR_LEN = 42.4, TIBIA_LEN = 84.4;
const float MOUNT_R = 102;                                   // body centre -> coxa shaft
// legs:                 fr    mr    rr    fl    ml    rl
const float MOUNT_ANG[6] = { -45, -90, -135,  45,  90,  135 };  // deg, 0 = forward, + = left
const bool  IS_LEFT[6]   = { false, false, false, true, true, true };
const int   LEG_BASE[6]  = { 0, 4, 8, 24, 20, 16 };          // coxa ch (femur +1, tibia +2)
// wiring: fr 0-2, mr 4-6, rr(br) 8-10 on PCA 0x40 | rl(bl) 16-18, ml 20-22, fl 24-26 on PCA 0x41
const char *LEG_NAME[6]  = { "fr", "mr", "rr", "fl", "ml", "rl" };
const char *JOINT_NAME[3] = { "coxa", "femur", "tibia" };

// ---- calibration {dir, trim, min, max}. Trims reset to 0 for the rebuilt V2 legs.
// If a joint sits a few degrees off at 'p0', change its trim (e.g. +5 / -5).
// If a joint moves the WRONG way, flip its dir (+1 <-> -1).
// directions: coxa >90 = forward, femur >90 = UP, tibia >90 = foot OUT
struct Cal { int dir; int trim; int minDeg; int maxDeg; };
Cal CAL[6][3] = {
  /* fr */ { {+1, 0, 45, 135}, {+1, 0, 40, 165}, {+1,  0, 45, 180} },
  /* mr */ { {+1, 0, 45, 135}, {+1, 0, 40, 165}, {+1,  0, 45, 180} },
  /* rr */ { {+1, 0, 45, 135}, {+1, 0, 40, 165}, {+1,  0, 45, 180} },
  /* fl */ { {-1, 0, 45, 135}, {-1, 0, 40, 165}, {-1,  0, 45, 180} },
  /* ml */ { {-1, 0, 45, 135}, {-1, 0, 40, 165}, {-1,  0, 45, 180} },
  /* rl */ { {-1, 0, 45, 135}, {-1, 0, 40, 165}, {-1,  0, 45, 180} },
};

// ---- stance ----
float STAND_OUT = 70;    // foot distance OUT from the coxa shaft (mm). Smaller = tibia more upright = less load (was 85)
float STAND_Z   = 75;    // foot depth below the femur shaft = body height (mm)
float LAY_Z     = 40;    // foot depth where the feet just touch the floor while the body LIES on it
                         //  (measure: femur shaft height above the table when lying, roughly)
// ---- stand-up / sit poses (joint angles) ----
int TUCK_FEMUR = 150;    // femur angle used to lift the legs off the floor while lying

// ---- walking ----
float STEP_LEN  = 40;    // stride length (mm)
float STEP_LIFT = 25;    // foot lift (mm)
float TURN_DEG  = 14;    // body turn per step (deg)
float CYCLE_RIPPLE = 1.6, CYCLE_TRIPOD = 1.0;   // seconds per full gait cycle (normal speed)

// ---- wave ----
int WAVE_FEMUR = 155, WAVE_TIBIA = 120, WAVE_TIBIA_FLAP = 20, WAVE_COXA_SWING = 20, WAVE_TIMES = 3;
float LEAN_SHIFT = 35;   // how far the body leans back before waving (mm)
float LEAN_PITCH = 10;   // how much the nose tilts up (deg)

// ---- misc ----
int  moveMs = 500;
unsigned long SIT_RELAX_MS = 30000;      // go limp after this long sitting
const char *AP_NAME = "ServoSpidey", *AP_PASS = "spidey123";
// =============================================================================

Adafruit_PWMServoDriver pcaA(0x40), pcaB(0x41);
WebServer server(80);

enum State { LIMP, SITTING, STANDING, WALKING };
float SCARE_CM = 15;
bool scaredOn = true;
bool quietWalk = false;
unsigned long backUntil = 0, scareCooldown = 0;
bool followMode = false;      // follow your hand with the sonar
bool breatheOn = true;        // body gently goes up/down while standing still
bool waveDetect = true;       // wave your hand in front of the sonar twice -> it waves back
volatile float sonarLast = 999; volatile uint32_t sonarSeq = 0;   // shared sonar reading (one ping for everything)
enum EyeMood { EYE_NORMAL, EYE_HAPPY, EYE_ANGRY, EYE_SCARED, EYE_SAD, EYE_LOVE, EYE_SLEEPY, EYE_SLEEP, EYE_DIZZY, EYE_OFF, EYE_WINK,
              EYE_SURPRISED, EYE_SUSPICIOUS, EYE_CONFUSED, EYE_STARS, EYE_BORED, EYE_CRY, EYE_KO, EYE_SHY, EYE_THINK, EYE_COUNT };
volatile int eyeMoodNow = EYE_NORMAL, eyeMoodBase = EYE_NORMAL;
volatile unsigned long eyeMoodUntil = 0;
volatile float eyeLookX = 0, eyeLookY = 0;          // target -1..1 (x+ = screen right, y+ = down)
volatile unsigned long eyeLookUntil = 0;
volatile float eyeDist = 999; volatile unsigned long eyeDistAt = 0;   // last sonar reading for the screen
volatile unsigned long eyeBootAt = 0, eyeGlitchAt = 0;               // power-on animation / glitch moments
bool eyeFx = true;                                                    // scanlines + random glitches             // explicit look holds until then, then idle glances
State state = LIMP;
float cur[6][3];              // current joint angles (typed / right-leg convention)
bool  live = false;
float foot[6][3];             // current foot positions in leg-local coords (x out, y fwd, z down)
String pending = "";
bool flat = false;            // stretched out flat on its belly (stand pulls the legs back in first)
bool laid = false;            // lying with legs folded under (stand unfolds them first)
unsigned long lastActive = 0;
int clampWarn = 0;

// walking
bool  tripod = false;
float speedMul = 1.0;
float vx = 0, vy = 0, vturn = 0;   // commanded direction (-1..1)
float scaleNow = 0;                // ramps 0..1 for smooth start/stop
float gphase = 0;
bool  finishing = false;
bool  swingAllowed[6];
const float OFF_RIPPLE[6] = { 2.0/3, 1.0/3, 0.0, 1.0/6, 5.0/6, 0.5 };  // fr mr rr fl ml rl
const float OFF_TRIPOD[6] = { 0.0, 0.5, 0.0, 0.5, 0.0, 0.5 };          // {fr,rr,ml} vs {mr,fl,rl}

void pollInputs();

// =============================== servo output ===============================
int degToUs(float d) { return 500 + (int)(constrain(d, 0, 180) * 2000.0 / 180.0 + 0.5); }

void writeJoint(int L, int J, float a) {
  float c = constrain(a, CAL[L][J].minDeg, CAL[L][J].maxDeg);
  if (c != a && clampWarn < 20) { Serial.printf("  limit: %s %s %.0f -> %.0f\n", LEG_NAME[L], JOINT_NAME[J], a, c); clampWarn++; }
  float s = 90 + CAL[L][J].trim + CAL[L][J].dir * (c - 90);
  int ch = LEG_BASE[L] + J;
  if (ch < 16) pcaA.writeMicroseconds(ch, degToUs(s)); else pcaB.writeMicroseconds(ch - 16, degToUs(s));
  cur[L][J] = c;
  live = true;
}

// =============================== sound (MAX98357A on I2S) ===============================
// Sounds play on the other CPU core, so walking never stutters while it makes noise.
#define I2S_BCLK 15
#define I2S_LRC  16
#define I2S_DOUT 17
#define SND_RATE 22050
I2SClass i2s;
QueueHandle_t sndQueue;
struct SndMsg { int16_t id; char text[110]; };    // id >= 0: synth sound, -1: speak text, -2: play clip
ESP8266SAM sam;
int samVoice = ESP8266SAM::VOICE_ROBOT;
float sndVolume = 0.4;       // 0.0 - 1.0
bool  muted = false;
bool  talkative = true;     // robot voice phrases on events (talk on / talk off)
bool  soundOk = false;

enum Snd { S_STARTUP, S_STAND, S_SIT, S_LAY, S_HELLO, S_HAPPY, S_SAD, S_ANGRY, S_LAUGH, S_YES, S_NO,
           S_TALK, S_ALERT, S_DANCE, S_WORK, S_WOBBLE, S_CURIOUS, S_YAWN, S_SLEEP, S_GO, S_STOP,
           S_OOOH, S_HMM, S_OOH, S_DANCE2, S_TADA, S_GRUNT, S_HUP, S_PHEW, S_WEE, S_WOO, S_CREAK, S_SNORE,
           S_WAKE, S_PING, S_HELLO2, S_SCARED, S_LOVE, S_BOING, S_COUNT };
const char *SND_NAME[S_COUNT] = { "startup", "stand", "sit", "lay", "hello", "happy", "sad", "angry", "laugh", "yes", "no",
                                  "talk", "alert", "dance", "work", "wobble", "curious", "yawn", "sleep", "go", "stop",
                                  "oooh", "hmm", "ooh", "dance2", "tada", "grunt", "hup", "phew", "wee", "woo", "creak", "snore",
                                  "wake", "ping", "hello2", "scared", "love", "boing" };
volatile bool sndBusy = false;

int16_t sbuf[256];
float sphase = 0;
volatile float sndLevel = 0;                     // 0..1 loudness right now (the screen mouth uses it)
volatile bool sndAbort = false;
volatile bool sndTalking = false;                // true only for voice (clips, speech, babble) -> screen mouth moves

// every bit of sound goes out through here, so we can measure how loud it is
void sndWrite(int16_t *b, int n) {
  if (sndAbort) return;                          // being cut off -> skip the rest quickly
  int pk = 0;
  for (int i = 0; i < n; i += 4) { int a = abs(b[i]); if (a > pk) pk = a; }
  float v = pk / (32000.0f * max(sndVolume, 0.05f));
  sndLevel = v > 1 ? 1 : v;
  i2s.write((uint8_t *)b, n * 2);
}

// one note: slide f1 -> f2 Hz, wave 0 = smooth (sine), 1 = buzzy (square), vib = vibrato depth (Hz)
void snote(float f1, float f2, int ms, int wave, float vib) {
  int total = SND_RATE * ms / 1000;
  for (int done = 0; done < total; ) {
    int n = min(256, total - done);
    for (int i = 0; i < n; i++) {
      float k = (float)(done + i) / total;
      float f = f1 + (f2 - f1) * k + vib * sin(2 * PI * 6 * (done + i) / (float)SND_RATE);
      sphase += 2 * PI * f / SND_RATE;
      if (sphase > 2 * PI) sphase -= 2 * PI;
      float env = wave == 2 ? min(1.0f, min(k * 6, (1 - k) * 5))  // voice: slow swell in/out
                            : min(1.0f, min(k * 25, (1 - k) * 25)); // no clicks
      float v = wave == 1 ? (sphase < PI ? 0.6f : -0.6f)                                          // buzzy
              : wave == 2 ? 0.6f * sin(sphase) + 0.3f * sin(2 * sphase) + 0.15f * sin(3 * sphase)   // voice-ish "ooo"
              : sin(sphase);
      sbuf[i] = (int16_t)(v * 30000 * sndVolume * env);
    }
    sndWrite(sbuf, n);
    done += n;
  }
}
void srest(int ms) {
  memset(sbuf, 0, sizeof(sbuf));
  int total = SND_RATE * ms / 1000;
  for (int done = 0; done < total; done += 256) sndWrite(sbuf, min(256, total - done));
}
void shiss(int ms, float level) {
  int total = SND_RATE * ms / 1000;
  for (int done = 0; done < total; ) {
    int n = min(256, total - done);
    for (int i = 0; i < n; i++) {
      float k = (float)(done + i) / total;
      sbuf[i] = (int16_t)(random(-30000, 30000) * sndVolume * level * min(1.0f, (1 - k) * 3));
    }
    sndWrite(sbuf, n);
    done += n;
  }
}
void babble(int notes) {                         // robot "talking"
  for (int i = 0; i < notes; i++) {
    float a = random(600, 2600), b = random(600, 2600);
    snote(a, b, random(40, 110), random(0, 4) == 0, 0);
    if (random(0, 3) == 0) srest(random(20, 60));
  }
}

void playSound(int s) {
  switch (s) {
    case S_STARTUP: snote(200, 1800, 350, 0, 0); srest(40); snote(900, 2400, 70, 0, 0); snote(2400, 1500, 60, 0, 0); srest(40); snote(1300, 2900, 80, 0, 0); break;
    case S_STAND:   snote(300, 900, 350, 0, 0); snote(900, 1300, 120, 0, 0); break;
    case S_SIT:     snote(900, 400, 300, 0, 0); break;
    case S_LAY:     snote(800, 300, 600, 0, 20); break;
    case S_HELLO:   snote(900, 1600, 120, 0, 0); srest(40); snote(1100, 2000, 180, 0, 0); srest(60); babble(5); break;
    case S_HAPPY:   { const float n[] = { 784, 988, 1175, 1568 }; for (float f : n) { snote(f, f * 1.05, 90, 0, 0); srest(25); } break; }
    case S_SAD:     snote(650, 420, 500, 0, 15); srest(80); snote(500, 300, 700, 0, 15); break;
    case S_ANGRY:   for (int i = 0; i < 3; i++) { snote(140, 110, 160, 1, 0); shiss(90, 0.4); } break;
    case S_LAUGH:   for (int i = 0; i < 5; i++) { snote(1000 - i * 40, 750 - i * 40, 80, 0, 0); srest(45); } break;
    case S_YES:     snote(700, 700, 90, 0, 0); srest(40); snote(1050, 1050, 140, 0, 0); break;
    case S_NO:      snote(500, 500, 120, 1, 0); srest(50); snote(330, 330, 220, 1, 0); break;
    case S_TALK:    babble(10); break;
    case S_ALERT:   shiss(250, 0.6); snote(1400, 900, 150, 1, 0); break;
    case S_DANCE:   { const float n[] = { 523, 659, 784, 659, 880, 784, 659, 523, 587, 698, 880, 698, 784, 784, 1047, 0 };
                      for (int i = 0; i < 16; i++) { if (n[i]) snote(n[i], n[i], 150, 0, 0); else srest(150); srest(25); } break; }
    case S_WORK:    snote(300, 250, 120, 1, 0); srest(60); snote(350, 300, 120, 1, 0); break;      // push-up grunt
    case S_WOBBLE:  snote(500, 900, 600, 0, 120); break;
    case S_CURIOUS: snote(500, 1400, 300, 0, 0); srest(80); snote(1200, 1500, 100, 0, 0); break;
    case S_YAWN:    snote(400, 900, 400, 0, 10); snote(900, 350, 500, 0, 10); break;
    case S_SLEEP:   snote(700, 250, 800, 0, 25); break;
    case S_GO:      snote(1200, 1200, 60, 0, 0); srest(30); snote(1600, 1600, 80, 0, 0); break;
    case S_STOP:    snote(1300, 800, 120, 0, 0); break;
    // --- voice-ish sounds (wave 2) ---
    case S_OOOH:    snote(260, 430, 500, 2, 6); snote(430, 430, 700, 2, 14); snote(430, 330, 500, 2, 10); break;   // amazed "ooooooh"
    case S_HMM:     snote(220, 240, 450, 2, 4); snote(240, 330, 250, 2, 0); break;                                 // "hmm?"
    case S_OOH:     snote(380, 560, 350, 2, 10); break;                                                             // little "ooh!"
    case S_SCARED:  snote(900, 1500, 120, 0, 0); snote(1500, 1300, 500, 0, 60); break;                              // "eek!"
    case S_LOVE:    snote(600, 900, 250, 2, 8); srest(40); snote(700, 1100, 250, 2, 8); srest(40); snote(1100, 700, 500, 2, 12); break;
    // --- dance part 2 + ta-da ---
    case S_DANCE2:  { const float n[] = { 659, 784, 988, 784, 698, 880, 1047, 880, 784, 988, 1175, 988, 1047, 1319, 1568 };
                      for (int i = 0; i < 15; i++) { snote(n[i], n[i], 160, 0, 0); srest(30); } break; }
    case S_TADA:    snote(523, 523, 110, 0, 0); srest(30); snote(784, 784, 110, 0, 0); srest(30); snote(1047, 1047, 550, 0, 18); break;
    // --- workout ---
    case S_GRUNT:   snote(190, 140, 380, 1, 6); break;
    case S_HUP:     snote(400, 700, 160, 2, 0); break;
    case S_PHEW:    shiss(500, 0.35); snote(500, 300, 250, 2, 0); break;
    // --- twist / stretch ---
    case S_WEE:     snote(500, 1300, 350, 0, 0); break;
    case S_WOO:     snote(1300, 500, 350, 0, 0); break;
    case S_CREAK:   for (int i = 0; i < 4; i++) { snote(180 + random(0, 80), 160, 70, 1, 0); srest(15); } break;
    // --- sleeping / waking ---
    case S_SNORE:   snote(110, 160, 900, 1, 0); shiss(700, 0.15); break;
    case S_WAKE:    snote(300, 600, 200, 2, 0); srest(50); snote(500, 1200, 150, 0, 0); snote(1200, 1800, 100, 0, 0); break;
    // --- auto mode ---
    case S_PING:    snote(1800, 1800, 45, 0, 0); break;
    case S_BOING:   snote(140, 1100, 230, 0, 60); snote(1100, 700, 160, 0, 90); break;            // springy "boing!"
    case S_HELLO2:  snote(800, 1500, 120, 0, 0); srest(30); snote(1000, 1800, 120, 0, 0); srest(30); snote(1300, 2400, 220, 0, 20); srest(60); babble(8); break;
  }
  srest(30);
}

// SAM speech -> our I2S (same speaker, same volume)
class SpideyOut : public AudioOutput {
public:
  int16_t b[256]; int n = 0;
  bool begin() override { n = 0; return true; }
  bool ConsumeSample(int16_t s[2]) override {
    float v = s[0] * sndVolume * 1.6f;
    b[n++] = (int16_t)constrain(v, -32000.0f, 32000.0f);
    if (n == 256) { sndWrite(b, 256); n = 0; }
    return true;
  }
  bool stop() override { if (n) { sndWrite(b, n); n = 0; } return true; }
};
SpideyOut samOut;

int findClip(const char *name) {
  for (int i = 0; i < NUM_CLIPS; i++) if (!strcasecmp(CLIPS[i].name, name)) return i;
  return -1;
}
// clips are 11025 Hz unsigned 8-bit -> upsample x2 to 22050 Hz
void playClip(int c) {
  const uint8_t *d = CLIPS[c].data; uint32_t len = CLIPS[c].len;
  int n = 0;
  for (uint32_t i = 0; i < len; i++) {
    float a = ((int)d[i] - 128) * 256.0f, bb = ((int)d[i + 1 < len ? i + 1 : i] - 128) * 256.0f;
    sbuf[n++] = (int16_t)constrain(a * sndVolume * 1.8f, -32000.0f, 32000.0f);
    sbuf[n++] = (int16_t)constrain((a + bb) * 0.5f * sndVolume * 1.8f, -32000.0f, 32000.0f);
    if (n >= 256) { sndWrite(sbuf, n); n = 0; }
  }
  if (n) sndWrite(sbuf, n);
}

void soundTask(void *) {
  SndMsg m;
  while (true) if (xQueueReceive(sndQueue, &m, portMAX_DELAY)) {
    sndAbort = false; sndBusy = true;
    sndTalking = m.id < 0 || m.id == S_TALK || m.id == S_HELLO || m.id == S_HELLO2 || m.id == S_LAUGH ||
                 m.id == S_OOOH || m.id == S_HMM || m.id == S_OOH;     // music / beeps -> no mouth
    if (m.id >= 0) playSound(m.id);
    else if (m.id == -1) { sam.SetVoice((ESP8266SAM::SAMVoice)samVoice); sam.Say(&samOut, m.text); samOut.stop(); srest(40); }
    else if (m.id == -2) { int c = findClip(m.text); if (c >= 0) { playClip(c); srest(40); } }
    sndBusy = false; sndLevel = 0;
  }
}
void say(int s) { eyeForSound(s); if (soundOk && !muted) { SndMsg m; m.id = s; m.text[0] = 0; xQueueSend(sndQueue, &m, 0); } }   // non-blocking
// stop whatever is playing / waiting, so the NEXT sound comes out exactly with the movement
void sndCut() {
  if (!soundOk) return;
  xQueueReset(sndQueue);
  if (sndBusy) sndAbort = true;
}
void sayNow(int s) { sndCut(); say(s); }
// wait (max ms) until the speaker is quiet - so a song starts after a voice clip, not on top of it / late
void waitQuiet(int ms) {
  unsigned long t0 = millis();
  delay(30);
  while ((sndBusy || uxQueueMessagesWaiting(sndQueue)) && millis() - t0 < (unsigned long)ms) delay(10);
}
void sayIfQuiet(int s) { if (soundOk && !muted && !sndBusy && uxQueueMessagesWaiting(sndQueue) == 0) say(s); }
void speak(const char *txt) {                     // robot voice says any text
  if (!soundOk || muted) return;
  SndMsg m; m.id = -1; strncpy(m.text, txt, sizeof(m.text) - 1); m.text[sizeof(m.text) - 1] = 0;
  xQueueSend(sndQueue, &m, 0);
}
bool playClipNamed(const char *name) {           // recorded clip, if it exists
  if (findClip(name) >= 0) eyeForClip(name);
  if (!soundOk || muted || findClip(name) < 0) return false;
  SndMsg m; m.id = -2; strncpy(m.text, name, sizeof(m.text) - 1); m.text[sizeof(m.text) - 1] = 0;
  xQueueSend(sndQueue, &m, 0);
  return true;
}
// an event: your recorded clip if there is one, otherwise robot noise + robot voice
void sayEvent(const char *clipName, int synth, const char *phrase) {
  if (playClipNamed(clipName)) return;
  if (synth >= 0) say(synth);
  if (phrase && talkative) speak(phrase);
}

void soundBegin() {
  i2s.setPins(I2S_BCLK, I2S_LRC, I2S_DOUT);
  soundOk = i2s.begin(I2S_MODE_STD, SND_RATE, I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO);
  if (!soundOk) { Serial.println("speaker: I2S failed to start"); return; }
  sndQueue = xQueueCreate(8, sizeof(SndMsg));
  sam.SetVoice((ESP8266SAM::SAMVoice)samVoice);
  xTaskCreatePinnedToCore(soundTask, "sound", 8192, NULL, 2, NULL, 0);   // higher priority than the eye
}

void relaxAll() {
  if (live) { say(S_SLEEP); eyeMood(EYE_SLEEP, 0); }
  for (int c = 0; c < 16; c++) { pcaA.setPWM(c, 0, 4096); pcaB.setPWM(c, 0, 4096); }
  live = false; state = LIMP;
  Serial.println("relaxed (limp)");
}

// smooth joint-space move of all legs (servos that were limp jump, one leg at a time)
void moveJoints(float t[6][3], int ms) {
  if (!live) {
    for (int L = 0; L < 6; L++) { for (int J = 0; J < 3; J++) writeJoint(L, J, t[L][J]); delay(80); }
    return;
  }
  float s[6][3]; memcpy(s, cur, sizeof(s));
  unsigned long t0 = millis();
  while (true) {
    float k = (millis() - t0) / (float)max(ms, 1); if (k > 1) k = 1;
    float e = 0.5 - 0.5 * cos(k * PI);
    for (int L = 0; L < 6; L++) for (int J = 0; J < 3; J++) writeJoint(L, J, s[L][J] + (t[L][J] - s[L][J]) * e);
    pollInputs();
    if (k >= 1) break;
    delay(20);
  }
}

// =============================== kinematics ===============================
// leg-local foot (x out from coxa shaft, y forward, z down from femur shaft) -> joint angles
bool ik(float x, float y, float z, float out[3]) {
  float coxa = atan2(y, x) * 180 / PI;
  float L = sqrt(x * x + y * y) - COXA_LEN;
  float D = sqrt(L * L + z * z);
  if (D > FEMUR_LEN + TIBIA_LEN - 1) D = FEMUR_LEN + TIBIA_LEN - 1;
  if (D < fabs(FEMUR_LEN - TIBIA_LEN) + 1) return false;
  float femurUp = acos((FEMUR_LEN * FEMUR_LEN + D * D - TIBIA_LEN * TIBIA_LEN) / (2 * FEMUR_LEN * D)) - atan2(z, L);
  float knee = acos((FEMUR_LEN * FEMUR_LEN + TIBIA_LEN * TIBIA_LEN - D * D) / (2 * FEMUR_LEN * TIBIA_LEN));
  out[0] = 90 + coxa;                 // >90 = forward
  out[1] = 90 + femurUp * 180 / PI;   // >90 = up
  out[2] = knee * 180 / PI;           // 90 = tibia square to femur, >90 = foot out
  return true;
}

void setFoot(int L, float x, float y, float z) {
  float a[3];
  if (!ik(x, y, z, a)) return;
  for (int J = 0; J < 3; J++) writeJoint(L, J, a[J]);
  foot[L][0] = x; foot[L][1] = y; foot[L][2] = z;
}

// straight-line move of all feet (leg-local) to targets
void moveFeet(float t[6][3], int ms) {
  float s[6][3]; memcpy(s, foot, sizeof(s));
  unsigned long t0 = millis();
  while (true) {
    float k = (millis() - t0) / (float)max(ms, 1); if (k > 1) k = 1;
    float e = 0.5 - 0.5 * cos(k * PI);
    for (int L = 0; L < 6; L++)
      setFoot(L, s[L][0] + (t[L][0] - s[L][0]) * e, s[L][1] + (t[L][1] - s[L][1]) * e, s[L][2] + (t[L][2] - s[L][2]) * e);
    pollInputs();
    if (k >= 1) break;
    delay(20);
  }
}

// body-frame (X forward, Y left, mm from body centre) foot -> leg-local
void bodyToLocal(int L, float bx, float by, float &x, float &y) {
  float a = MOUNT_ANG[L] * PI / 180;
  float ux = cos(a), uy = sin(a);                         // outward
  float vx_ = IS_LEFT[L] ? sin(a) : -sin(a);              // "forward" for this leg's coxa
  float vy_ = IS_LEFT[L] ? -cos(a) : cos(a);
  float dx = bx - MOUNT_R * ux, dy = by - MOUNT_R * uy;
  x = dx * ux + dy * uy;
  y = dx * vx_ + dy * vy_;
}

void neutralBody(int L, float &bx, float &by) {
  float a = MOUNT_ANG[L] * PI / 180;
  bx = (MOUNT_R + STAND_OUT) * cos(a);
  by = (MOUNT_R + STAND_OUT) * sin(a);
}

// =============================== poses ===============================
void standUp() {
  if (state == WALKING) return;
  float t[6][3];
  if (state == STANDING) {                                // already up: just re-centre
    for (int L = 0; L < 6; L++) { t[L][0] = STAND_OUT; t[L][1] = 0; t[L][2] = STAND_Z; }
    moveFeet(t, moveMs);
    return;
  }
  if (laid) { sndCut(); sayEvent("wakeup", S_WAKE, "i am awake"); }
  if (laid) unfoldUp();
  if (flat) { sndCut(); sayEvent("wakeup", S_WAKE, "i am awake"); unFlat(); }
  Serial.println("stand 1/4: legs up, then reach down");
  float touch[3]; ik(STAND_OUT, 0, LAY_Z, touch);       // joint angles with the foot just touching the floor
  // 1) lift every leg off the floor (body still lying) - femur up
  for (int L = 0; L < 6; L++) { t[L][0] = 90; t[L][1] = TUCK_FEMUR; t[L][2] = live ? cur[L][2] : touch[2]; }
  moveJoints(t, 900);
  // 2) swing the tibias to the touch-down angle (in the air)
  for (int L = 0; L < 6; L++) { t[L][0] = 90; t[L][1] = TUCK_FEMUR; t[L][2] = touch[2]; }
  moveJoints(t, 700);
  // 3) lower the feet until they touch the floor close under the body
  for (int L = 0; L < 6; L++) { t[L][0] = touch[0]; t[L][1] = touch[1]; t[L][2] = touch[2]; }
  moveJoints(t, 700);
  for (int L = 0; L < 6; L++) { foot[L][0] = STAND_OUT; foot[L][1] = 0; foot[L][2] = LAY_Z; }
  Serial.println("stand 4/4: pushing the body up");
  // 4) push the body up SLOWLY (feet stay in close = low femur load)
  float f[6][3];
  for (int L = 0; L < 6; L++) { f[L][0] = STAND_OUT; f[L][1] = 0; f[L][2] = STAND_Z; }
  sayNow(S_STAND);                                      // rising "whoop" exactly as the body goes up
  moveFeet(f, 2200);
  state = STANDING;
  eyeMood(EYE_NORMAL, 0);
  Serial.println("standing");
}

void sitDown() {
  if (state == STANDING) sayNow(S_SIT);
  if (state == WALKING) return;
  if (state != STANDING) { Serial.println("(not standing)"); return; }
  Serial.println("sitting...");
  float f[6][3];
  for (int L = 0; L < 6; L++) { f[L][0] = STAND_OUT; f[L][1] = 0; f[L][2] = LAY_Z - 5; }
  moveFeet(f, 1800);                                      // lower body onto the floor
  float t[6][3];
  for (int L = 0; L < 6; L++) { t[L][0] = 90; t[L][1] = TUCK_FEMUR; t[L][2] = cur[L][2]; }
  moveJoints(t, 800);                                     // lift the legs (body rests on the floor)
  state = SITTING;
  lastActive = millis();
  eyeMood(EYE_SLEEPY, 0);
  Serial.println("sitting (will relax soon)");
}

// lean the body back (feet slide forward under it) and tilt the nose up
void leanFeet(float shift, float pitchDeg, float t[6][3]) {
  for (int L = 0; L < 6; L++) {
    float nx, ny; neutralBody(L, nx, ny);
    float x, y; bodyToLocal(L, nx + shift, ny, x, y);
    t[L][0] = x; t[L][1] = y; t[L][2] = STAND_Z + nx * tan(pitchDeg * PI / 180);
  }
}

// wave hi: lean back, lift front-right (or BOTH front legs), wave, put them down, stand straight
void wave(bool both) {
  if (state != STANDING) { Serial.println("stand first"); return; }
  Serial.println(both ? "leaning back + waving with both front legs" : "leaning back + waving");
  float f[6][3];
  leanFeet(LEAN_SHIFT, LEAN_PITCH, f);
  moveFeet(f, 1200);                                   // 1) lean back (weight onto middle + rear legs)

  const int legs[2] = { 0, 3 };                        // fr, fl
  int nL = both ? 2 : 1;
  float t[6][3]; memcpy(t, cur, sizeof(t));
  float c0[2];
  for (int i = 0; i < nL; i++) { int L = legs[i]; c0[i] = t[L][0]; t[L][1] = WAVE_FEMUR; t[L][2] = WAVE_TIBIA; }
  moveJoints(t, 600);                                  // 2) lift the front leg(s) up high
  sndCut();                                            // "hello!" exactly when the leg starts waving
  if (both) sayEvent("hello2", S_HELLO2, "hello everyone"); else sayEvent("hello", S_HELLO, "hello");
  if (!both) eyeMood(EYE_WINK, 2500);                  // ;)

  for (int w = 0; w < WAVE_TIMES; w++) {               // 3) wave (two legs wave in opposite directions)
    for (int dirn = 1; dirn >= -1; dirn -= 2) {
      for (int i = 0; i < nL; i++) {
        int L = legs[i]; int sgn = (i == 0) ? dirn : -dirn;
        t[L][0] = c0[i] + sgn * WAVE_COXA_SWING;
        t[L][2] = WAVE_TIBIA + sgn * WAVE_TIBIA_FLAP;
      }
      moveJoints(t, 280);
    }
  }
  for (int i = 0; i < nL; i++) {                       // 4) put the leg(s) back down where they were
    int L = legs[i]; float s3[3]; ik(f[L][0], f[L][1], f[L][2], s3);
    for (int J = 0; J < 3; J++) t[L][J] = s3[J];
  }
  moveJoints(t, 600);
  float n[6][3];
  for (int L = 0; L < 6; L++) { n[L][0] = STAND_OUT; n[L][1] = 0; n[L][2] = STAND_Z; }
  moveFeet(n, 1000);                                   // 5) stand up straight again
}

// =============================== tricks ===============================
float TUCK_TIBIA = 50;       // lay: tibia folded in (foot tucked under the femur)
float SONAR_STOP_CM = 25;    // auto: turn away if something is closer than this (cm)
#define SONAR_TRIG 4
#define SONAR_ECHO 5
bool autoMode = false;       // walk around on its own, avoiding obstacles
bool holdPose = false;       // lay: stay curled up (no auto-relax)

bool interrupted() { pollInputs(); return pending.length() > 0; }   // a new command stops a trick early

// feet stay put on the floor, the BODY moves: shift tx/ty/tz (mm, x fwd, y left, z up) + roll/pitch/yaw (deg)
void bodyFeet(float tx, float ty, float tz, float roll, float pitch, float yaw, float t[6][3]) {
  float r = roll * PI / 180, p = -pitch * PI / 180, y = yaw * PI / 180;
  float cr = cos(r), sr = sin(r), cp = cos(p), sp = sin(p), cy = cos(y), sy = sin(y);
  float R[3][3] = { { cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr },
                    { sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr },
                    { -sp,     cp * sr,                cp * cr } };
  for (int L = 0; L < 6; L++) {
    float nx, ny; neutralBody(L, nx, ny);
    float d[3] = { nx - tx, ny - ty, -STAND_Z - tz };
    float b[3];
    for (int i = 0; i < 3; i++) b[i] = R[0][i] * d[0] + R[1][i] * d[1] + R[2][i] * d[2];
    float x, yy; bodyToLocal(L, b[0], b[1], x, yy);
    t[L][0] = x; t[L][1] = yy; t[L][2] = -b[2];
  }
}
void bodyMove(float tx, float ty, float tz, float roll, float pitch, float yaw, int ms) {
  float f[6][3]; bodyFeet(tx, ty, tz, roll, pitch, yaw, f); moveFeet(f, ms);
}
bool needStand() { if (state != STANDING) { Serial.println("stand first"); return true; } return false; }

// ---- lay: fold the legs underneath (knee out, tibia tucked under the femur) and rest the body on the floor
float FOLD_FEMUR = 105, FOLD_TIBIA = 45;   // legs folded, body still held up on them
float LAY_FEMUR  = 55;                     // then femurs go down -> body settles onto the floor

// joint angles -> foot (x out, z down) - the opposite of ik()
void fk(float fem, float kn, float &x, float &z) {
  float u = (fem - 90) * PI / 180, t = u - (180 - kn) * PI / 180;
  x = COXA_LEN + FEMUR_LEN * cos(u) + TIBIA_LEN * cos(t);
  z = -(FEMUR_LEN * sin(u) + TIBIA_LEN * sin(t));
}
const int TRI[2][3] = { { 0, 2, 4 }, { 1, 3, 5 } };   // {fr, rr, ml} and {mr, fl, rl}

// NEW lay: body goes down onto the floor FIRST (like sit), then the legs fold up in the air beside the body.
// The legs never carry the body while folded, so getting up is easy: unfold in the air -> normal stand-up.
// (the old lay tucked the feet UNDER the body - the servos couldn't push the body back up from there)
float LAY_UP_FEMUR = 160;     // femur angle while folded (high, so the folded foot stays above the floor)
                              // lower it a bit (e.g. 150) if the legs hit the lid/body when folded
void layDown() {
  if (state != STANDING) { Serial.println("stand first"); return; }
  sayNow(S_YAWN); sayEvent("goodnight", S_LAY, "good night");
  Serial.println("lay 1/3: body down onto the floor");
  float f[6][3];
  for (int L = 0; L < 6; L++) { f[L][0] = STAND_OUT; f[L][1] = 0; f[L][2] = LAY_Z - 5; }
  moveFeet(f, 1800);
  Serial.println("lay 2/3: legs up");
  float t[6][3]; memcpy(t, cur, sizeof(t));
  const int pairs[3][2] = { { 0, 3 }, { 1, 4 }, { 2, 5 } };       // front, middle, back pairs
  for (int p = 0; p < 3; p++) {
    for (int i = 0; i < 2; i++) { int L = pairs[p][i]; t[L][0] = 90; t[L][1] = LAY_UP_FEMUR; }
    moveJoints(t, 450);
  }
  Serial.println("lay 3/3: fold the tibias in");
  for (int L = 0; L < 6; L++) t[L][2] = FOLD_TIBIA;
  moveJoints(t, 900);
  state = SITTING; holdPose = true; laid = true;
  eyeMood(EYE_SLEEP, 0);
  Serial.println("lying down, legs folded (type stand to get up)");
}

// get out of the lay pose: all in the air, no load. Open the tibias, bring the femurs to the sit pose.
void unfoldUp() {
  Serial.println("unfolding (legs in the air)...");
  float t[6][3]; memcpy(t, cur, sizeof(t));
  if (t[0][1] < 120) {                                    // still in the OLD lay pose (feet under the body)?
    Serial.println("old lay pose detected - lifting legs one by one first");
    const int order[6] = { 0, 3, 1, 4, 2, 5 };
    for (int i = 0; i < 6; i++) { int L = order[i]; t[L][0] = 90; t[L][1] = LAY_UP_FEMUR; t[L][2] = FOLD_TIBIA; moveJoints(t, 700); }
  }
  for (int L = 0; L < 6; L++) { t[L][0] = 90; t[L][1] = LAY_UP_FEMUR; t[L][2] = 90; }
  moveJoints(t, 800);                                     // open the tibias (feet swing out, away from the floor)
  for (int L = 0; L < 6; L++) t[L][1] = TUCK_FEMUR;
  moveJoints(t, 500);                                     // same pose as after 'sit'
  laid = false; state = SITTING;
}

// ---- flat: lie on the belly and stretch every leg out as far as it can (lazy spider sunbathing)
float FLAT_SPREAD = 25;     // front legs swing this many degrees forward, back legs backward
void stretchFlat() {
  if (state != STANDING) { Serial.println("stand first"); return; }
  sayNow(S_YAWN);
  Serial.println("flat 1/4: belly down onto the floor");
  float f[6][3];
  for (int L = 0; L < 6; L++) { f[L][0] = STAND_OUT; f[L][1] = 0; f[L][2] = LAY_Z - 5; }
  moveFeet(f, 1800);
  Serial.println("flat 2/4: legs up + spread");
  float t[6][3]; memcpy(t, cur, sizeof(t));
  const float spread[6] = { FLAT_SPREAD, 0, -FLAT_SPREAD, FLAT_SPREAD, 0, -FLAT_SPREAD };   // fr mr rr fl ml rl
  for (int L = 0; L < 6; L++) { t[L][0] = 90 + spread[L]; t[L][1] = TUCK_FEMUR; }
  moveJoints(t, 700);
  Serial.println("flat 3/4: big stretch in the air");
  sayNow(S_WOBBLE);
  for (int L = 0; L < 6; L++) t[L][2] = 180;                  // tibias fully straight
  moveJoints(t, 900);
  delay(300);
  Serial.println("flat 4/4: lower the straight legs onto the floor");
  float down[3]; ik(COXA_LEN + 118, 0, LAY_Z - 3, down);      // almost as far out as the leg reaches, foot just on the floor
  for (int L = 0; L < 6; L++) { t[L][1] = down[1]; t[L][2] = down[2]; }
  moveJoints(t, 1300);
  sayNow(S_PHEW);
  eyeMood(EYE_HAPPY, 2000); eyeMoodBase = EYE_SLEEPY;
  state = SITTING; holdPose = true; flat = true;
  Serial.println("stretched out flat (type stand to get up)");
}
// back from flat: legs up in the air, tibias in, coxas straight -> same as after 'sit'
void unFlat() {
  Serial.println("pulling the legs back in...");
  float t[6][3]; memcpy(t, cur, sizeof(t));
  for (int L = 0; L < 6; L++) t[L][1] = TUCK_FEMUR;
  moveJoints(t, 800);                                         // straight legs lift up
  for (int L = 0; L < 6; L++) { t[L][0] = 90; t[L][2] = 90; }
  moveJoints(t, 700);                                         // coxas back, tibias bend in
  flat = false; state = SITTING;
}

// ---- hop: fake jump (feet stay on the floor - a real jump would wreck MG90S gears)
// crouch slowly, spring up fast past normal height, little bounce, settle
void hop() {
  if (needStand()) return;
  Serial.println("hop!");
  eyeMood(EYE_SURPRISED, 700);
  bodyMove(0, 0, -25, 0, -4, 0, 650);                 // 1) crouch down (wind up), nose slightly down
  if (interrupted()) { bodyMove(0, 0, 0, 0, 0, 0, 400); return; }
  delay(150);
  sayNow(S_BOING); eyeMood(EYE_STARS, 1800);
  bodyMove(0, 0, 15, 0, 5, 0, 160);                   // 2) SPRING up fast, above normal height
  delay(80);
  bodyMove(0, 0, -10, 0, 0, 0, 170);                  // 3) "landing" squash
  bodyMove(0, 0, 4, 0, 0, 0, 150);                    // 4) little bounce
  bodyMove(0, 0, 0, 0, 0, 0, 200);                    // 5) settle
}

void dance() {
  if (needStand()) return;
  Serial.println("dancing!");
  sndCut(); sayEvent("dance", -1, "lets dance");
  waitQuiet(2500);                                                      // let it finish talking first
  say(S_DANCE);                                                         // song part 1 while swaying
  for (int i = 0; i < 4 && !interrupted(); i++) { bodyMove(0, 15, -10, -6, 0, 0, 350); bodyMove(0, -15, -10, 6, 0, 0, 350); }
  sayNow(S_DANCE2); eyeMood(EYE_DIZZY, 3200);                             // part 2 during the circles (dizzy eye)
  for (int k = 0; k <= 24 && !interrupted(); k++) {
    float a = k * PI / 6;
    bodyMove(15 * cos(a), 15 * sin(a), 0, 5 * sin(a), -5 * cos(a), 0, 120);
  }
  for (int i = 0; i < 3 && !interrupted(); i++) { sayNow(S_WEE); bodyMove(0, 0, 0, 0, 0, 18, 280); sayNow(S_WOO); bodyMove(0, 0, 0, 0, 0, -18, 280); }
  if (!interrupted()) { sayNow(S_TADA); sayEvent("thanks", -1, "thank you"); eyeMood(EYE_STARS, 2500); bodyMove(0, 0, -15, 0, -12, 0, 600); delay(500); }   // bow + ta-da
  bodyMove(0, 0, 0, 0, 0, 0, 600);
}

void pushups() {
  if (needStand()) return;
  Serial.println("push-ups!");
  eyeMood(EYE_ANGRY, 4800);                                           // determined face
  for (int i = 0; i < 3 && !interrupted(); i++) {
    sayNow(S_GRUNT); bodyMove(0, 0, -25, 0, 0, 0, 700);
    sayNow(S_HUP);   bodyMove(0, 0, 10, 0, 0, 0, 700);
  }
  sayNow(S_PHEW); sayEvent("cool", -1, nullptr);
  bodyMove(0, 0, 0, 0, 0, 0, 500);
}

void twist() {
  if (needStand()) return;
  for (int i = 0; i < 3 && !interrupted(); i++) {
    sayNow(S_WEE); eyeLook(0.8, 0, 450); bodyMove(0, 0, 0, 0, 0, 18, 400);
    sayNow(S_WOO); eyeLook(-0.8, 0, 450); bodyMove(0, 0, 0, 0, 0, -18, 400);
  }
  bodyMove(0, 0, 0, 0, 0, 0, 400);
}

void lookAround() {
  if (needStand()) return;
  Serial.println("looking around...");
  sayNow(S_OOOH);                                                           // amazed "ooooooh" looking up
  eyeLook(0, -0.9, 1500); bodyMove(-10, 0, 5, 0, 12, 0, 700);  if (!interrupted()) delay(1000);
  if (!interrupted()) { sayNow(S_HMM); eyeLook(0.9, 0, 1200); bodyMove(0, 0, 0, 0, 5, 18, 700); delay(500); }     // "hmm?" left
  if (!interrupted()) { sayNow(S_OOH); eyeLook(-0.9, 0, 1300); bodyMove(0, 0, 0, 0, 5, -18, 900); delay(400); }    // "ooh!" right
  if (!interrupted()) { sayNow(S_HMM); eyeLook(0, 0.9, 1200); bodyMove(10, 0, -10, 0, -10, 0, 700); delay(500); } // "hmm" down
  bodyMove(0, 0, 0, 0, 0, 0, 600);
}

void stretch() {
  if (needStand()) return;
  Serial.println("stretching...");
  sayNow(S_YAWN);
  const int order[6] = { 0, 3, 1, 4, 2, 5 };              // fr fl mr ml rr rl
  for (int i = 0; i < 6 && !interrupted(); i++) {
    int L = order[i];
    float f[6][3]; memcpy(f, foot, sizeof(f));
    f[L][2] = STAND_Z - 30; moveFeet(f, 300);                              // lift
    sayNow(S_CREAK);
    f[L][0] = STAND_OUT + 25; f[L][2] = STAND_Z - 25; moveFeet(f, 400);    // reach out
    delay(250);
    f[L][0] = STAND_OUT; f[L][2] = STAND_Z - 30; moveFeet(f, 300);
    f[L][2] = STAND_Z; moveFeet(f, 300);                                   // put it down
  }
  sayNow(S_HAPPY);
}

float sonarCM() {
  digitalWrite(SONAR_TRIG, LOW); delayMicroseconds(2);
  digitalWrite(SONAR_TRIG, HIGH); delayMicroseconds(10);
  digitalWrite(SONAR_TRIG, LOW);
  unsigned long t = pulseIn(SONAR_ECHO, HIGH, 25000);
  float d = t ? t * 0.0343f / 2 : 999;
  eyeDist = d; eyeDistAt = millis();                // the screen shows a "something's close" ring
  return d;
}

// auto mode: walk forward, turn right while something is too close
void autoUpdate() {
  static unsigned long last = 0;
  static bool turning = false;
  if (!autoMode || millis() - last < 120) return;
  last = millis();
  float d = sonarCM();
  static unsigned long lastPing = 0;
  if (d < 80 && millis() - lastPing > (unsigned long)max(150.0f, d * 12)) { sayIfQuiet(S_PING); lastPing = millis(); }
  if (!turning && d < SONAR_STOP_CM) { turning = true; startWalk(0, 0, -1); Serial.printf("auto: obstacle %.0f cm -> turning\n", d); sayEvent("whoa", S_ALERT, "whoa"); }
  else if (turning && d > SONAR_STOP_CM + 15) { turning = false; startWalk(1, 0, 0); Serial.println("auto: clear -> forward"); }
  else if (state == STANDING) { turning = false; startWalk(1, 0, 0); }
}

// =============================== animated robot eyes (GC9A01 round screen) ===============================
// Drawn into a frame buffer in PSRAM and pushed to the screen ~25x per second on the other CPU core.
#define TFT_SCK   12
#define TFT_MOSI  11
#define TFT_DC    13
#define TFT_CS    10
#define TFT_RST   14
#define EYE_ROTATION 3      // 0-3: turn the picture to match how the screen is mounted
#define EYE_FLIP_X   false  // true if the eye looks the wrong way when it turns/strafes

Adafruit_GC9A01A tft(TFT_CS, TFT_DC, TFT_RST);
GFXcanvas16 *eyeCanvas = nullptr;
bool eyeOk = false;


static inline uint16_t rgb(uint8_t r, uint8_t g, uint8_t b) { return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3); }

void eyeMood(int m, unsigned long ms) {               // ms = 0 -> stays (becomes the base mood)
  if (ms == 0) { eyeMoodBase = m; eyeMoodNow = m; eyeMoodUntil = 0; }
  else { eyeMoodNow = m; eyeMoodUntil = millis() + ms; }
}
void eyeLook(float x, float y, unsigned long ms) {
  eyeLookX = EYE_FLIP_X ? -x : x; eyeLookY = y; eyeLookUntil = millis() + ms;
}

void drawHeart(GFXcanvas16 &c, int x, int y, int s, uint16_t col) {
  c.fillCircle(x - s / 2, y - s / 4, s / 2 + 1, col);
  c.fillCircle(x + s / 2, y - s / 4, s / 2 + 1, col);
  c.fillTriangle(x - s - 1, y - s / 6, x + s + 1, y - s / 6, x, y + s + s / 4, col);
}

// one glowing robot eye: rounded rectangle with a soft halo
void glowEye(GFXcanvas16 &c, int x, int y, int w, int h, uint16_t col, uint16_t glow) {
  if (h < 4) { c.fillRoundRect(x - w / 2, y - 2, w, 4, 2, col); return; }       // closed = thin line
  c.fillRoundRect(x - w / 2 - 6, y - h / 2 - 6, w + 12, h + 12, 22, glow);      // halo
  int r = min(w, h) / 3;
  c.fillRoundRect(x - w / 2, y - h / 2, w, h, r, col);
  c.fillRoundRect(x - w / 2 + 8, y - h / 2 + 8, w / 4, h / 5, 4, rgb(225, 255, 255));   // little shine
}

// 5-point star (for the "stars" eyes)
void drawStar(GFXcanvas16 &c, int x, int y, float r, float rot, uint16_t col) {
  float px[10], py[10];
  for (int i = 0; i < 10; i++) {
    float a = rot - PI / 2 + i * PI / 5, rr = (i & 1) ? r * 0.45 : r;
    px[i] = x + cos(a) * rr; py[i] = y + sin(a) * rr;
  }
  for (int i = 0; i < 10; i++) c.fillTriangle(x, y, px[i], py[i], px[(i + 1) % 10], py[(i + 1) % 10], col);
}
// thick line (for X X eyes)
void thickLine(GFXcanvas16 &c, int x0, int y0, int x1, int y1, int th, uint16_t col) {
  for (int dx = -th / 2; dx <= th / 2; dx++) for (int dy = -th / 2; dy <= th / 2; dy++) c.drawLine(x0 + dx, y0 + dy, x1 + dx, y1 + dy, col);
}

// classic robot face: two glowing light-blue eyes
// extras: talking mouth (moves with the real sound), "something is close" ring from the sonar,
// power-on animation, wink, scanlines + little random glitches (eye fx to turn off)
float eyeTalk = 0;                                   // smoothed loudness for the mouth

void renderEye(GFXcanvas16 &c, float t, float lx, float ly, float blink) {
  const int CY = 112, GAP = 50;            // eye centres at 120 +/- GAP (a bit high to leave room for the mouth)
  int m = eyeMoodNow;
  c.fillScreen(0);
  if (m == EYE_OFF) return;

  uint16_t col = rgb(70, 220, 255), glow = rgb(0, 60, 90);              // light blue
  if (m == EYE_ANGRY)  { col = rgb(255, 60, 40);  glow = rgb(90, 0, 0); }
  if (m == EYE_LOVE)   { col = rgb(255, 70, 150); glow = rgb(90, 0, 40); }
  if (m == EYE_SAD)    { col = rgb(80, 150, 255); glow = rgb(0, 30, 80); }
  if (m == EYE_DIZZY)  { col = rgb(190, 120, 255); glow = rgb(50, 0, 90); }
  if (m == EYE_STARS)  { col = rgb(255, 220, 60);  glow = rgb(90, 70, 0); }
  if (m == EYE_CRY)    { col = rgb(80, 150, 255); glow = rgb(0, 30, 80); }
  if (m == EYE_KO)     { col = rgb(200, 200, 210); glow = rgb(40, 40, 50); }
  if (eyeTalk > 0.05 && m != EYE_ANGRY && m != EYE_LOVE && m != EYE_STARS && m != EYE_KO)                // halo pulses while it talks
    glow = rgb(0, 60 + eyeTalk * 80, 90 + eyeTalk * 110);

  // power-on: a line draws across, then the eyes open out of it
  unsigned long bt = millis() - eyeBootAt;
  bool booting = eyeBootAt && bt < 1600;
  if (booting && bt < 550) {
    int wdt = 200 * bt / 550;
    c.fillRect(120 - wdt / 2, CY - 2, wdt, 4, col);
    c.fillRect(120 - wdt / 2 - 4, CY - 4, 4, 8, rgb(225, 255, 255));
    c.fillRect(120 + wdt / 2, CY - 4, 4, 8, rgb(225, 255, 255));
    return;
  }

  // sonar: how close is something? (0 = far, 1 = touching)
  float near = 0;
  if (millis() - eyeDistAt < 700 && eyeDist < 60) near = 1 - (eyeDist - 5) / 55.0;
  near = constrain(near, 0.0f, 1.0f);

  float jx = 0, jy = 0;
  if (m == EYE_SCARED) { jx = random(-3, 4); jy = random(-3, 4); }
  if (m == EYE_SUSPICIOUS) { lx = 0.75 * (sin(t * 0.7) > 0 ? 1 : -1); ly = 0; }   // side-eye, switching sides
  if (m == EYE_THINK)      { lx = 0.6; ly = -0.75; }                              // looking up, thinking
  if (m == EYE_SHY || m == EYE_BORED) ly = 0.45;                                  // looking down
  if (m == EYE_CONFUSED)   jx = 4 * sin(t * 3);                                   // slow head-tilt wobble
  int ox = lx * 32 + jx, oy = ly * 22 + jy;                              // both eyes move together
  int w = 64, h = 84;
  if (near > 0 && m == EYE_NORMAL) { w += near * 10; h += near * 14; }   // eyes widen when something comes close
  if (m == EYE_SCARED) { w = 46; h = 62; }
  if (m == EYE_SLEEPY) h = 34;
  if (m == EYE_SLEEP)  h = 0;
  if (m == EYE_SURPRISED) { w = 78; h = 78; }                            // big round eyes
  if (m == EYE_BORED) h = 70;
  // looking sideways: the eye on that side gets a bit bigger (fake 3D)
  int wl = w - lx * 10, wr = w + lx * 10, hl = h - lx * 12, hr = h + lx * 12;
  if (m == EYE_SUSPICIOUS) { hl = 30; hr = 46; }                         // squinting, one more than the other
  if (m == EYE_CONFUSED)   { wl = 74; hl = 96; wr = 48; hr = 56; }       // one big eye, one small
  float open = 1 - blink;
  if (booting) { float p = (bt - 550) / 1050.0; open = p < 0.7 ? p / 0.7 * 1.1 : 1.1 - (p - 0.7) / 0.3 * 0.1; }  // opens with a little overshoot
  hl = max(0, (int)(hl * open)); hr = max(0, (int)(hr * open));
  int xl = 120 - GAP + ox, xr = 120 + GAP + ox, y = CY + oy;

  if (m == EYE_LOVE) {
    float beat = 1 + 0.12 * sin(t * 9);
    drawHeart(c, xl, y, (int)(30 * beat), col);
    drawHeart(c, xr, y, (int)(30 * beat), col);
  } else if (m == EYE_STARS) {                                            // sparkly spinning star eyes
    float pulse = 1 + 0.15 * sin(t * 10);
    drawStar(c, xl, y, 40 * pulse, t * 2, glow); drawStar(c, xr, y, 40 * pulse, -t * 2, glow);
    drawStar(c, xl, y, 32 * pulse, t * 2, col);  drawStar(c, xr, y, 32 * pulse, -t * 2, col);
    for (int k = 0; k < 4; k++) {                                         // little twinkles around
      float a = t * 1.5 + k * PI / 2; int sx = 120 + cos(a) * 100, sy = 120 + sin(a) * 70;
      int sz = 3 + 3 * (0.5 + 0.5 * sin(t * 8 + k));
      c.fillRect(sx - sz, sy - 1, sz * 2, 3, rgb(255, 255, 200)); c.fillRect(sx - 1, sy - sz, 3, sz * 2, rgb(255, 255, 200));
    }
  } else if (m == EYE_KO) {                                               // X X  knocked out
    for (int k = 0; k < 2; k++) {
      int cx = k ? xr : xl;
      thickLine(c, cx - 26, y - 26, cx + 26, y + 26, 9, col);
      thickLine(c, cx - 26, y + 26, cx + 26, y - 26, 9, col);
    }
    for (int k = 0; k < 3; k++) {                                         // little stars circling the head
      float a = t * 3 + k * 2 * PI / 3;
      drawStar(c, 120 + cos(a) * 70, 40 + sin(a) * 14, 8, t * 4, rgb(255, 220, 60));
    }
  } else if (m == EYE_SURPRISED) {                                        // O O
    for (int k = 0; k < 2; k++) {
      int cx = k ? xr : xl, rr = (k ? wr : wl) / 2, hh = (k ? hr : hl);
      if (hh < 8) { c.fillRoundRect(cx - rr, y - 2, rr * 2, 4, 2, col); continue; }   // blinking
      c.fillCircle(cx, y, rr + 6, glow); c.fillCircle(cx, y, rr, col);
      c.fillCircle(cx - rr / 3, y - rr / 3, rr / 4, rgb(225, 255, 255));
    }
    if (eyeTalk < 0.04) { c.fillCircle(120, 186, 12, col); c.fillCircle(120, 186, 6, 0); }   // little "o" mouth
  } else if (m == EYE_DIZZY) {                                            // spinning swirl eyes
    for (int k = 0; k < 2; k++) {
      int cx = k ? xr : xl;
      for (int r = 34; r > 6; r -= 9) c.drawCircle(cx, y, r, col), c.drawCircle(cx, y, r - 1, col);
      float a = t * 8 + k * PI;
      c.fillCircle(cx + cos(a) * 26, y + sin(a) * 26, 7, rgb(255, 255, 255));
    }
  } else {
    if (m == EYE_WINK) {                                                  // left eye closed as a happy ^ curve
      c.fillCircle(xl, y + 14, 40, glow); c.fillCircle(xl, y + 26, 40, 0);
      c.fillCircle(xl, y + 18, 34, col);  c.fillCircle(xl, y + 28, 34, 0);
    } else glowEye(c, xl, y, wl, hl, col, glow);
    glowEye(c, xr, y, wr, hr, col, glow);

    if (m == EYE_HAPPY) {                                                 // ^ ^ : black arcs cut the bottom
      c.fillCircle(xl, y + 30, 52, 0);
      c.fillCircle(xr, y + 30, 52, 0);
    }
    if (m == EYE_ANGRY) {                                                 // \ / brows cut the inner top
      c.fillTriangle(xl - w / 2 - 8, y - h / 2 - 8, xl + w / 2 + 8, y - h / 2 - 8, xl + w / 2 + 8, y - h / 2 + 34, 0);
      c.fillTriangle(xr - w / 2 - 8, y - h / 2 - 8, xr + w / 2 + 8, y - h / 2 - 8, xr - w / 2 - 8, y - h / 2 + 34, 0);
    }
    if (m == EYE_SAD) {                                                   // / \ : outer tops droop
      c.fillTriangle(xl - w / 2 - 8, y - h / 2 - 8, xl + w / 2 + 8, y - h / 2 - 8, xl - w / 2 - 8, y - h / 2 + 30, 0);
      c.fillTriangle(xr - w / 2 - 8, y - h / 2 - 8, xr + w / 2 + 8, y - h / 2 - 8, xr + w / 2 + 8, y - h / 2 + 30, 0);
      int ty = y + h / 2 + 4 + ((int)(t * 50) % 40);                       // a tear
      c.fillCircle(xr + 14, ty, 6, rgb(120, 190, 255));
      c.fillTriangle(xr + 8, ty - 2, xr + 20, ty - 2, xr + 14, ty - 13, rgb(120, 190, 255));
    }
    if (m == EYE_BORED) {                                                 // flat heavy lids: -_-
      c.fillRect(0, y - 70, 240, 70 - 4, 0);
      c.fillRect(xl - wl / 2 - 6, y - 6, wl + 12, 4, col); c.fillRect(xr - wr / 2 - 6, y - 6, wr + 12, 4, col);
    }
    if (m == EYE_SUSPICIOUS) {                                            // straight lid line over each eye
      c.fillRect(xl - wl / 2 - 8, y - hl / 2 - 9, wl + 16, 5, col); c.fillRect(xr - wr / 2 - 8, y - hr / 2 - 9, wr + 16, 5, col);
    }
    if (m == EYE_CONFUSED) {                                              // a bobbing "?"
      c.setTextColor(rgb(255, 230, 90)); c.setTextSize(4);
      c.setCursor(184, 40 + 4 * sin(t * 4)); c.print("?");
    }
    if (m == EYE_SHY) {                                                   // ^ ^ + pink blush
      c.fillCircle(xl, y + 30, 52, 0); c.fillCircle(xr, y + 30, 52, 0);
      uint16_t pink = rgb(255, 90, 140);
      for (int k = 0; k < 3; k++) { c.drawLine(xl - 22 + k * 12, y + 30, xl - 28 + k * 12, y + 40, pink); c.drawLine(xr - 14 + k * 12, y + 30, xr - 20 + k * 12, y + 40, pink); }
      c.fillRoundRect(xl - 30, y + 26, 36, 12, 6, rgb(130, 30, 70)); c.fillRoundRect(xr - 6, y + 26, 36, 12, 6, rgb(130, 30, 70));
    }
    if (m == EYE_THINK) {                                                 // "..." thinking dots
      for (int k = 0; k < 3; k++) {
        bool on = ((int)(t * 3) % 4) > k;
        c.fillCircle(150 + k * 18, 190 - k * 6, 5, on ? col : glow);
      }
    }
    if (m == EYE_CRY) {                                                   // sad lids + two streams of tears
      c.fillTriangle(xl - w / 2 - 8, y - h / 2 - 8, xl + w / 2 + 8, y - h / 2 - 8, xl - w / 2 - 8, y - h / 2 + 30, 0);
      c.fillTriangle(xr - w / 2 - 8, y - h / 2 - 8, xr + w / 2 + 8, y - h / 2 - 8, xr + w / 2 + 8, y - h / 2 + 30, 0);
      uint16_t tc = rgb(120, 190, 255);
      for (int k = 0; k < 2; k++) {
        int tx = k ? xr + 20 : xl - 20;
        for (int d = 0; d < 3; d++) {
          int ty = y + h / 2 + ((int)(t * 120) + d * 25) % 75;
          c.fillCircle(tx, ty, 5, tc); c.fillTriangle(tx - 5, ty - 1, tx + 5, ty - 1, tx, ty - 10, tc);
        }
      }
    }
    if (m == EYE_SCARED) {                                                // sweat drop
      c.fillCircle(196, 66, 8, rgb(140, 210, 255));
      c.fillTriangle(188, 64, 204, 64, 196, 48, rgb(140, 210, 255));
    }
    if (m == EYE_SLEEP) {                                                 // floating Zzz
      c.setTextColor(rgb(90, 180, 255));
      for (int k = 0; k < 3; k++) {
        float p = fmod(t * 0.5 + k / 3.0, 1.0);
        c.setTextSize(2 + k);
        c.setCursor(140 + k * 20 + p * 8, 90 - k * 24 - p * 26);
        c.print("z");
      }
    }
  }

  // talking mouth: little equaliser bars that bounce with the real sound
  if (eyeTalk > 0.04 && m != EYE_SLEEP) {
    const int N = 9, BW = 8, SP = 12, MY = 184;
    for (int i = 0; i < N; i++) {
      float shape = 1 - fabs(i - (N - 1) / 2.0) / ((N - 1) / 2.0) * 0.6;   // taller in the middle
      float wob = 0.55 + 0.45 * sin(t * 23 + i * 1.7) * sin(t * 13 + i * 0.9);
      int bh = 4 + eyeTalk * 44 * shape * wob;
      c.fillRoundRect(120 - (N * SP) / 2 + i * SP + 2, MY - bh / 2, BW, bh, 3, col);
    }
  }

  // sonar ring: an arc around the edge that grows (green -> yellow -> red) as something gets closer
  if (near > 0 && m != EYE_SLEEP) {
    uint16_t rc = near < 0.5 ? rgb(60 + near * 2 * 195, 230, 60) : rgb(255, 230 - (near - 0.5) * 2 * 200, 40);
    float span = near * PI * 0.9;                                         // grows out both ways from the top
    for (float a = -span; a <= span; a += 0.045) {
      float ang = -PI / 2 + a;
      c.fillCircle(120 + cos(ang) * 112, 120 + sin(ang) * 112, 3, rc);
    }
    char txt[12]; snprintf(txt, sizeof(txt), "%dcm", (int)eyeDist);
    c.setTextSize(1); c.setTextColor(rc);
    c.setCursor(120 - strlen(txt) * 3, 18); c.print(txt);
  }
}

// screen effects done straight on the picture: scanlines (old-TV / hologram look) and glitches
void eyeEffects(GFXcanvas16 &c, unsigned long now) {
  if (!eyeFx) return;
  uint16_t *buf = c.getBuffer();
  for (int y = 0; y < 240; y += 3) {                                      // every 3rd line a bit darker
    uint16_t *row = buf + y * 240;
    for (int x = 0; x < 240; x++) row[x] = (row[x] >> 1) & 0x7BEF;
  }
  static unsigned long nextGlitch = 8000;
  int m = eyeMoodNow;
  if (now > nextGlitch && m != EYE_SLEEP && m != EYE_OFF) { eyeGlitchAt = now; nextGlitch = now + random(9000, 25000); }
  if (eyeGlitchAt && now - eyeGlitchAt < 180) {                           // slide a few strips sideways for a moment
    for (int k = 0; k < 4; k++) {
      int y0 = random(40, 200), hh = random(3, 14), dx = random(-24, 25);
      for (int y = y0; y < min(240, y0 + hh); y++) {
        uint16_t *row = buf + y * 240;
        if (dx > 0) { memmove(row + dx, row, (240 - dx) * 2); memset(row, 0, dx * 2); }
        else if (dx < 0) { memmove(row, row - dx, (240 + dx) * 2); memset(row + 240 + dx, 0, -dx * 2); }
        if (k == 0) for (int x = 0; x < 240; x++) if (row[x]) row[x] |= 0xF800;   // one strip goes pink-ish
      }
    }
  }
}

void eyeTask(void *) {
  float lx = 0, ly = 0;
  unsigned long nextBlink = millis() + 2500, nextGlance = 0;
  unsigned long blinkStart = 0;
  while (true) {
    unsigned long now = millis();
    float t = now / 1000.0;
    if (eyeMoodUntil && now > eyeMoodUntil) { eyeMoodNow = eyeMoodBase; eyeMoodUntil = 0; }
    // idle glances
    float tx = eyeLookX, ty = eyeLookY;
    if (now > eyeLookUntil) {
      if (now > nextGlance) {
        eyeLookX = random(-60, 61) / 100.0; eyeLookY = random(-40, 41) / 100.0;
        nextGlance = now + random(900, 3200);
      }
      tx = eyeLookX; ty = eyeLookY;
      if (millis() - eyeDistAt < 700 && eyeDist < 60) { tx = 0; ty = 0; }   // something close -> stare straight at it
    }
    lx += (tx - lx) * 0.35; ly += (ty - ly) * 0.35;
    // mouth follows the sound (fast up, slower down)
    float lvl = (sndBusy && sndTalking) ? sndLevel : 0;
    eyeTalk += (lvl - eyeTalk) * (lvl > eyeTalk ? 0.6 : 0.25);
    // blinking
    float blink = 0;
    int m = eyeMoodNow;
    if (m != EYE_SLEEP && m != EYE_OFF && m != EYE_SCARED && now > nextBlink) { blinkStart = now; nextBlink = now + random(2200, 6000); }
    if (blinkStart && now - blinkStart < 220) { float p = (now - blinkStart) / 220.0; blink = p < 0.5 ? p * 2 : (1 - p) * 2; }
    renderEye(*eyeCanvas, t, lx, ly, blink);
    eyeEffects(*eyeCanvas, now);
    tft.drawRGBBitmap(0, 0, eyeCanvas->getBuffer(), 240, 240);
    vTaskDelay(1);
  }
}

void eyeBegin() {
  SPI.begin(TFT_SCK, -1, TFT_MOSI, TFT_CS);
  tft.begin();                                        // default SPI speed (the same that worked in the screen test)
  tft.setRotation(EYE_ROTATION);
  // quick colour test so you can see the screen is alive: red, green, blue
  tft.fillScreen(0xF800); delay(250); tft.fillScreen(0x07E0); delay(250); tft.fillScreen(0x001F); delay(250); tft.fillScreen(0);
  Serial.printf("eye: PSRAM %u bytes, free %u\n", ESP.getPsramSize(), ESP.getFreePsram());
  eyeCanvas = new GFXcanvas16(240, 240);
  if (!eyeCanvas || !eyeCanvas->getBuffer()) {
    Serial.println("eye: NOT enough memory for the eye picture -> set Tools > PSRAM = OPI PSRAM");
    tft.setTextColor(0xFFFF); tft.setTextSize(2); tft.setCursor(40, 110); tft.print("PSRAM off?");
    return;
  }
  eyeOk = true;
  Serial.println("eye: running");
  eyeBootAt = millis();                               // play the power-on animation
  xTaskCreatePinnedToCore(eyeTask, "eye", 6144, NULL, 1, NULL, 0);
}

// sounds and clips also change the eye
void eyeForSound(int s) {
  switch (s) {
    case S_HAPPY: case S_LAUGH: case S_YES: case S_TADA: case S_HELLO: case S_HELLO2: eyeMood(EYE_HAPPY, 2500); break;
    case S_ANGRY: case S_ALERT: case S_NO: eyeMood(EYE_ANGRY, 2500); break;
    case S_SCARED: eyeMood(EYE_SCARED, 2500); break;
    case S_SAD: eyeMood(EYE_SAD, 3500); break;
    case S_LOVE: eyeMood(EYE_LOVE, 3500); break;
    case S_YAWN: eyeMood(EYE_SLEEPY, 2500); break;
    case S_OOOH: case S_OOH: eyeMood(EYE_SURPRISED, 1800); break;
    case S_CURIOUS: case S_HMM: eyeMood(EYE_THINK, 1800); break;
    case S_PHEW: eyeMood(EYE_KO, 2200); break;
  }
}
void eyeForClip(const char *n) {
  if (!strcasecmp(n, "friend")) eyeMood(EYE_SHY, 3500);
  else if (!strcasecmp(n, "help")) eyeMood(EYE_SCARED, 2500);
  else if (!strcasecmp(n, "whoa")) eyeMood(EYE_SURPRISED, 2200);
  else if (!strcasecmp(n, "ouch")) eyeMood(EYE_KO, 2500);
  else if (!strcasecmp(n, "notabug")) eyeMood(EYE_ANGRY, 2500);
  else if (!strcasecmp(n, "bored")) eyeMood(EYE_BORED, 3500);
  else if (!strcasecmp(n, "who")) eyeMood(EYE_CONFUSED, 2500);
  else if (!strcasecmp(n, "hungry")) eyeMood(EYE_THINK, 3000);
  else if (!strcasecmp(n, "cool") || !strcasecmp(n, "yay")) eyeMood(EYE_STARS, 2800);
  else if (!strcasecmp(n, "lowbatt")) eyeMood(EYE_SLEEPY, 3000);
  else if (!strcasecmp(n, "lol") || !strcasecmp(n, "hello") ||
           !strcasecmp(n, "hello2") || !strcasecmp(n, "thanks") || !strcasecmp(n, "dance")) eyeMood(EYE_HAPPY, 2500);
}

// ---- scared: someone gets too close while it's standing -> eek + back away
void scaredUpdate() {
  static unsigned long last = 0;
  static int closeCount = 0;
  static uint32_t seen = 0;
  if (backUntil && millis() > backUntil) { backUntil = 0; stopWalk(); quietWalk = false; return; }
  if (sonarSeq == seen) return;                         // only look at NEW sonar readings
  seen = sonarSeq;
  if (!scaredOn || autoMode || followMode || backUntil || state != STANDING || millis() < scareCooldown) { closeCount = 0; return; }
  float d = sonarLast;
  closeCount = (d < SCARE_CM) ? closeCount + 1 : 0;
  if (closeCount >= 2) {                                // 2 readings in a row = really something there
    closeCount = 0;
    Serial.printf("scared! something at %.0f cm -> backing away\n", d);
    eyeMood(EYE_SCARED, 3000);
    sayNow(S_SCARED);
    playClipNamed("help");
    bodyMove(-20, 0, 8, 0, 14, 0, 220);                 // flinch: lean back, nose up
    delay(350);                                         // hold it for a moment
    quietWalk = true;
    startWalk(-1, 0, 0);                                // then back away
    backUntil = millis() + 1800;
    scareCooldown = millis() + 6000;
  }
}

// =============================== sonar features ===============================
// ONE ping every ~80 ms while standing/walking; scared, wave-detect and follow all use that reading.
void sonarPoll() {
  static unsigned long last = 0;
  if (autoMode) return;                                 // auto mode pings by itself
  if (state != STANDING && state != WALKING) return;
  if (millis() - last < 80) return;
  last = millis();
  sonarLast = sonarCM(); sonarSeq++;
}

// ---- wave your hand in front of it twice (closer than 35 cm, then away) -> it waves back
void waveDetectUpdate() {
  static uint32_t seen = 0;
  static bool wasNear = false;
  static unsigned long t1 = 0, cooldown = 0;
  if (sonarSeq == seen) return;
  seen = sonarSeq;
  if (!waveDetect || followMode || autoMode || backUntil || state != STANDING || millis() < cooldown) { wasNear = false; return; }
  float d = sonarLast;
  bool nearNow = d >= SCARE_CM && d < 35, farNow = d > 50;
  if (nearNow && !wasNear) {                            // hand came in
    wasNear = true;
    if (t1 && millis() - t1 < 2000) {                   // 2nd time within 2 s = a wave!
      t1 = 0; wasNear = false; cooldown = millis() + 6000;
      Serial.println("I saw a wave -> waving back");
      eyeMood(EYE_SURPRISED, 700);
      wave(false);
      lastActive = millis();
      return;
    }
    t1 = millis();
  } else if (farNow) wasNear = false;                    // hand went away
  if (t1 && millis() - t1 > 2000) t1 = 0;
}

// ---- follow: keeps ~20 cm from your hand. Closer -> backs off, further -> walks after it
float FOLLOW_NEAR = 14, FOLLOW_FAR = 24, FOLLOW_LOST = 70;
void followUpdate() {
  static uint32_t seen = 0;
  static float hist[3] = { 999, 999, 999 };
  static int want = 0;                                  // -1 back, 0 stop, 1 forward
  static unsigned long lostSince = 0;
  if (!followMode) { want = 0; return; }
  if (sonarSeq == seen) return;
  seen = sonarSeq;
  hist[0] = hist[1]; hist[1] = hist[2]; hist[2] = sonarLast;
  float a = hist[0], b = hist[1], c = hist[2];          // median of 3 = ignores one bad reading
  float d = max(min(a, b), min(max(a, b), c));
  int w;
  if (d < FOLLOW_NEAR) w = -1;
  else if (d <= FOLLOW_FAR) w = 0;
  else if (d < FOLLOW_LOST) w = 1;
  else w = 0;
  if (d >= FOLLOW_LOST) {
    if (!lostSince) lostSince = millis();
    if (millis() - lostSince > 1500 && eyeMoodNow != EYE_CONFUSED) eyeMood(EYE_CONFUSED, 1500);   // where did you go?
  } else lostSince = 0;
  if (w == want) return;
  want = w;
  quietWalk = true;
  if (w == 0) stopWalk();
  else { startWalk(w > 0 ? 1 : -0.7, 0, 0); eyeMood(w > 0 ? EYE_HAPPY : EYE_SURPRISED, 900); }
}

// ---- breathing: while standing still, the body slowly rises and sinks a few mm
void breatheUpdate() {
  static unsigned long last = 0;
  static float amp = 0;
  bool ok = breatheOn && state == STANDING && !followMode && !autoMode && !backUntil && millis() - lastActive > 1500;
  if (!ok) { amp = 0; return; }
  if (millis() - last < 40) return;
  last = millis();
  amp = min(1.0f, amp + 0.02f);                         // fade in over ~2 s (no jerk)
  float ph = millis() / 1000.0 * 2 * PI / 3.4;          // one breath every 3.4 s
  float f[6][3];
  bodyFeet(0, 0, 3.5 * amp * sin(ph), 0, 1.2 * amp * sin(ph - 0.6), 0, f);
  for (int L = 0; L < 6; L++) setFoot(L, f[L][0], f[L][1], f[L][2]);
}

// ---- demo: a ~90 s show, for the video / leaving it running at Maker Faire. Any command stops it.
bool demoWait(int ms) {
  unsigned long t0 = millis();
  while (millis() - t0 < (unsigned long)ms) { if (interrupted()) return false; delay(20); }
  return true;
}
void demoShow() {
  Serial.println("DEMO starting (any command stops it)");
  if (state != STANDING) { standUp(); if (!demoWait(800)) return; }
  playClipNamed("hello"); if (!demoWait(1500)) return;
  wave(false);                                   if (!demoWait(600)) return;
  // a few faces
  const int faces[9] = { EYE_SURPRISED, EYE_SUSPICIOUS, EYE_CONFUSED, EYE_STARS, EYE_SHY, EYE_CRY, EYE_ANGRY, EYE_LOVE, EYE_THINK };
  const int sounds[9] = { S_OOH, -1, S_HMM, S_TADA, S_LOVE, S_SAD, S_ANGRY, -1, S_HMM };
  for (int i = 0; i < 9; i++) { if (sounds[i] >= 0) sayNow(sounds[i]); eyeMood(faces[i], 1600); if (!demoWait(1600)) return; }
  eyeMood(EYE_NORMAL, 0);
  lookAround();                                  if (!demoWait(500)) return;
  playClipNamed("notabug");                      if (!demoWait(2000)) return;
  pushups();                                     if (!demoWait(600)) return;
  twist();                                       if (!demoWait(600)) return;
  dance();                                       if (!demoWait(1200)) return;
  hop();                                         if (!demoWait(300)) return;
  hop();                                         if (!demoWait(1000)) return;
  stretchFlat();                                 if (!demoWait(2500)) return;
  standUp();                                     if (!demoWait(800)) return;
  wave(true);                                    if (!demoWait(800)) return;
  playClipNamed("bye");
  Serial.println("DEMO done");
}

// =============================== gait ===============================
void startWalk(float x, float y, float turn) {
  if (state == SITTING || state == LIMP) { Serial.println("stand first"); return; }
  // eye looks where it's going (robot's left = screen right when you face it)
  if (turn != 0)   eyeLook(turn > 0 ? 0.85 : -0.85, 0, 600000);
  else if (y != 0) eyeLook(y > 0 ? 0.85 : -0.85, x > 0 ? 0.2 : x < 0 ? -0.3 : 0, 600000);
  else             eyeLook(0, x > 0 ? 0.25 : -0.45, 600000);
  vx = x; vy = y; vturn = turn;
  if (state != WALKING) {
    if (!autoMode && !quietWalk) sayNow(S_GO);
    // put every foot exactly at neutral before starting
    float f[6][3];
    for (int L = 0; L < 6; L++) { f[L][0] = STAND_OUT; f[L][1] = 0; f[L][2] = STAND_Z; }
    moveFeet(f, 300);
    gphase = 0; scaleNow = 0; finishing = false;
    state = WALKING;
  }
  finishing = false;
  Serial.printf("walk  x %.0f  y %.0f  turn %.0f   (%s)\n", vx, vy, vturn, tripod ? "tripod" : "ripple");
}

void stopWalk() {
  if (state != WALKING) return;
  eyeLookUntil = 0;                                   // back to idle glances
  vx = vy = vturn = 0;
}

void gaitUpdate(float dt) {
  if (dt > 0.05) dt = 0.05;                     // don't jump after a pause
  float target = (vx != 0 || vy != 0 || vturn != 0) ? 1 : 0;
  scaleNow += constrain(target - scaleNow, -dt * 2.0, dt * 2.0);   // ~0.5 s ramp

  float cycle = (tripod ? CYCLE_TRIPOD : CYCLE_RIPPLE) * speedMul;
  float duty  = tripod ? 0.5 : 2.0 / 3.0;
  const float *off = tripod ? OFF_TRIPOD : OFF_RIPPLE;
  gphase += dt / cycle; if (gphase >= 1) gphase -= 1;

  // fully stopped? finish the legs that are in the air, then stand still
  if (target == 0 && scaleNow < 0.001 && !finishing) {
    finishing = true;
    for (int L = 0; L < 6; L++) { float p = fmod(gphase + off[L], 1.0f); swingAllowed[L] = (p >= duty); }
  }

  bool anyAir = false;
  float th = vturn * TURN_DEG * PI / 180 / 2 * scaleNow;
  float tx = vx * STEP_LEN / 2 * scaleNow, ty = vy * STEP_LEN / 2 * scaleNow;
  for (int L = 0; L < 6; L++) {
    float p = fmod(gphase + off[L], 1.0f);
    float k, lift = 0;
    if (p < duty) {                       // stance: foot slides back +1 -> -1
      k = 1 - 2 * p / duty;
      if (finishing) swingAllowed[L] = false;
    } else {                              // swing: foot lifts and moves forward -1 -> +1
      float s = (p - duty) / (1 - duty);
      k = -1 + 2 * s;
      bool doLift = finishing ? swingAllowed[L] : true;
      if (doLift) { lift = sin(s * PI) * STEP_LIFT; anyAir = true; }
    }
    float nx, ny; neutralBody(L, nx, ny);
    float a = k * th;                     // rotate neutral point about body centre, then translate
    float bx = nx * cos(a) - ny * sin(a) + k * tx;
    float by = nx * sin(a) + ny * cos(a) + k * ty;
    float x, y; bodyToLocal(L, bx, by, x, y);
    setFoot(L, x, y, STAND_Z - lift);
  }
  if (finishing && !anyAir) {
    state = STANDING; finishing = false;
    if (!autoMode && !quietWalk) sayNow(S_STOP);
    Serial.println("stopped");
  }
}

// =============================== phone page ===============================
const char PAGE[] PROGMEM = R"HTML(<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no"><title>ServoSpidey</title><style>
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent;user-select:none;-webkit-user-select:none}
body{margin:0;background:#111;color:#eee;font-family:system-ui,sans-serif;display:flex;flex-direction:column;align-items:center;padding:14px}
h1{margin:2px 0;font-size:22px;color:#00e6ff}#st{color:#aaa;margin:4px 0 12px;height:20px}
.pad{display:grid;grid-template-columns:repeat(3,90px);grid-template-rows:repeat(3,90px);gap:10px}
button{border:0;border-radius:18px;background:#262626;color:#fff;font-size:28px;font-weight:600}
button:active{background:#00e6ff;color:#000}.stop{background:#b3261e;font-size:18px}
.row{display:grid;grid-template-columns:repeat(3,1fr);gap:10px;width:290px;margin-top:10px}
.row button{height:54px;font-size:16px}.on{background:#ff7a00!important;color:#000}
</style></head><body><h1>🕷️ ServoSpidey</h1><div id="st">ready</div>
<div class="pad">
<button onclick="c('wl')">↖</button><button onclick="c('w')">▲</button><button onclick="c('wr')">↗</button>
<button onclick="c('sl')">◀</button><button class="stop" onclick="c('x')">STOP</button><button onclick="c('sr')">▶</button>
<button onclick="c('bl')">↙</button><button onclick="c('b')">▼</button><button onclick="c('br')">↘</button></div>
<div class="row"><button onclick="c('l')">⟲ Turn L</button><span></span><button onclick="c('r')">Turn R ⟳</button></div>
<div class="row"><button onclick="c('stand')">🧍 Stand</button><button onclick="c('sit')">🪑 Sit</button><button onclick="c('wave')">👋 Wave</button></div>
<div class="row"><button onclick="c('lay')">😴 Lay</button><button onclick="c('wave2')">🙌 Both</button><button onclick="c('dance')">🕺 Dance</button></div>
<div class="row"><button onclick="c('pushup')">💪 Push-ups</button><button onclick="c('twist')">🌀 Twist</button><button onclick="c('look')">👀 Look</button></div>
<div class="row"><button onclick="c('stretch')">🧘 Stretch</button><button onclick="c('flat')">🛌 Flat</button><button onclick="c('auto')">🤖 Auto</button></div>
<div class="row"><button onclick="c('follow')">🐾 Follow</button><button onclick="c('demo')">🎬 Demo</button><button onclick="c('hop')">🦘 Hop</button></div>
<div class="row"><button onclick="c('out -5')">Feet in</button><button onclick="c('dist')">📏 Dist</button><button onclick="c('out +5')">Feet out</button></div>
<div class="row"><button onclick="c('say happy')">😀 Happy</button><button onclick="c('say sad')">😢 Sad</button><button onclick="c('say angry')">😠 Angry</button></div>
<div class="row"><button onclick="c('say talk')">🗣️ Talk</button><button onclick="c('say laugh')">😂 Laugh</button><button onclick="c('say hello')">👋 Hi</button></div>
<div class="row"><button onclick="c('clip hello')">👋 Hi!</button><button onclick="c('clip ouch')">🤕 Ouch</button><button onclick="c('clip yay')">🎉 Yay</button></div>
<div class="row"><button onclick="c('clip who')">❓ Who?</button><button onclick="c('clip notabug')">🕷️ Not a bug</button><button onclick="c('clip friend')">🤝 Friend?</button></div>
<div class="row"><button onclick="c('clip lol')">😂 Ha ha</button><button onclick="c('clip help')">🆘 Help!</button><button onclick="c('clip bye')">👋 Bye</button></div>
<div style="display:flex;gap:8px;width:290px;margin-top:12px"><input id="tx" placeholder="type something to say..." style="flex:1;border:0;border-radius:14px;padding:12px;font-size:16px;background:#262626;color:#fff"><button style="width:80px;height:46px;font-size:16px" onclick="c('speak '+document.getElementById('tx').value)">🗣️ Say</button></div>
<div class="row"><button onclick="c('voice robot')">🤖 Robot</button><button onclick="c('voice et')">👽 Alien</button><button onclick="c('voice elf')">🧝 Elf</button></div>
<div class="row"><button onclick="c('say oooh')">😮 Oooh</button><button onclick="c('say scared')">😱 Eek</button><button onclick="c('say love')">😍 Love</button></div>
<div class="row"><button onclick="c('eye surprised')">😲 Wow</button><button onclick="c('eye suspicious')">🤨 Sus</button><button onclick="c('eye confused')">❓ Huh</button></div>
<div class="row"><button onclick="c('eye stars')">🤩 Stars</button><button onclick="c('eye bored')">😑 Bored</button><button onclick="c('eye cry')">😭 Cry</button></div>
<div class="row"><button onclick="c('eye ko')">😵 KO</button><button onclick="c('eye shy')">☺️ Shy</button><button onclick="c('eye think')">🤔 Think</button></div>
<div class="row"><button onclick="c('eye wink')">😉 Wink</button><button onclick="c('eye dizzy')">😵 Dizzy</button><button onclick="c('eye glitch')">📺 Glitch</button></div>
<div class="row"><button onclick="c('say yes')">👍 Yes</button><button onclick="c('say no')">👎 No</button><button id="mu" onclick="mute()">🔇 Mute</button></div>
<div class="row"><button id="g1" class="on" onclick="g('ripple')">Ripple</button><button id="g2" onclick="g('tripod')">Tripod</button><button onclick="c('relax')">🫠 Relax</button></div>
<div class="row"><button id="s1" onclick="sp(1)">Slow</button><button id="s2" class="on" onclick="sp(2)">Normal</button><button id="s3" onclick="sp(3)">Fast</button></div>
<div class="row"><button onclick="c('height -10')">Lower</button><button onclick="c('p')">Info</button><button onclick="c('height +10')">Higher</button></div>
<script>
function c(x){document.getElementById('st').textContent=x+'…';
 fetch('/c?x='+encodeURIComponent(x)).then(r=>r.text()).then(t=>document.getElementById('st').textContent=t).catch(()=>document.getElementById('st').textContent='no connection')}
function sp(n){for(let i=1;i<4;i++)document.getElementById('s'+i).classList.toggle('on',i==n);c('speed '+n)}
let isMuted=false;function mute(){isMuted=!isMuted;document.getElementById('mu').classList.toggle('on',isMuted);c(isMuted?'mute':'unmute')}
function g(m){document.getElementById('g1').classList.toggle('on',m=='ripple');document.getElementById('g2').classList.toggle('on',m=='tripod');c('gait '+m)}
</script></body></html>)HTML";

const char *stateName() { return state == LIMP ? "limp" : state == SITTING ? "sitting" : state == STANDING ? "standing" : "walking"; }

void pollInputs() {
  server.handleClient();
  if (Serial.available()) {
    String s = Serial.readStringUntil('\n'); s.trim();
    if (s.length()) pending = s;
  }
}

// =============================== commands ===============================
int legIndex(const char *s) { for (int i = 0; i < 6; i++) if (s && !strcasecmp(s, LEG_NAME[i])) return i; return -1; }
int jointIndex(const char *s) {
  if (!s) return -1;
  for (int i = 0; i < 3; i++) if (!strcasecmp(s, JOINT_NAME[i])) return i;
  if (!strcasecmp(s, "c")) return 0; if (!strcasecmp(s, "f")) return 1; if (!strcasecmp(s, "t")) return 2;
  return -1;
}

void runCommand(String line) {
  if (line.startsWith("speak ") || line.startsWith("Speak ")) {   // speak <any text>
    String t = line.substring(6); t.trim();
    bool m = muted; muted = false; speak(t.c_str()); muted = m;
    Serial.println("speaking: " + t);
    return;
  }
  char buf[48]; line.toCharArray(buf, sizeof(buf));
  char *tok[5] = {0}; int n = 0;
  for (char *p = strtok(buf, " "); p && n < 5; p = strtok(NULL, " ")) tok[n++] = p;
  if (!n) return;
  String k = tok[0]; k.toLowerCase();
  lastActive = millis(); clampWarn = 0; holdPose = false; backUntil = 0; quietWalk = false;
  if (k != "auto" && autoMode) { autoMode = false; Serial.println("auto mode off"); }
  if (k != "follow" && followMode) { followMode = false; stopWalk(); quietWalk = false; Serial.println("follow mode off"); }

  // walking direction commands work while walking
  if      (k == "w")  startWalk( 1, 0, 0);
  else if (k == "b")  startWalk(-1, 0, 0);
  else if (k == "l")  startWalk( 0, 0, 1);
  else if (k == "r")  startWalk( 0, 0, -1);
  else if (k == "sl") startWalk( 0, 1, 0);
  else if (k == "sr") startWalk( 0, -1, 0);
  else if (k == "wl") startWalk( 0.707,  0.707, 0);   // diagonal: forward + left
  else if (k == "wr") startWalk( 0.707, -0.707, 0);   // forward + right
  else if (k == "bl") startWalk(-0.707,  0.707, 0);   // back + left
  else if (k == "br") startWalk(-0.707, -0.707, 0);   // back + right
  else if (k == "x")  stopWalk();
  else if (k == "gait" && n == 2) { tripod = !strcasecmp(tok[1], "tripod"); Serial.printf("gait %s\n", tripod ? "tripod" : "ripple"); }
  else if (k == "speed" && n == 2) { int v = atoi(tok[1]); speedMul = v == 1 ? 1.5 : v == 3 ? 0.7 : 1.0; Serial.printf("speed %d\n", v); }
  else if (k == "say" && n == 2) {
      int found = -1;
      for (int i = 0; i < S_COUNT; i++) if (!strcasecmp(tok[1], SND_NAME[i])) found = i;
      if (found >= 0) { bool m = muted; muted = false; say(found); muted = m; }
      else { Serial.print("sounds:"); for (int i = 0; i < S_COUNT; i++) { Serial.print(' '); Serial.print(SND_NAME[i]); } Serial.println(); }
    }
  else if (k == "voice" && n == 2) {
    const char *vn[6] = { "sam", "elf", "robot", "stuffy", "oldlady", "et" };
    for (int i = 0; i < 6; i++) if (!strcasecmp(tok[1], vn[i])) { samVoice = i; Serial.printf("voice %s\n", vn[i]); speak("hello"); }
  }
  else if (k == "talk" && n == 2) { talkative = !strcasecmp(tok[1], "on"); Serial.printf("talking %s\n", talkative ? "on" : "off"); }
  else if (k == "clip" && n == 2) { bool m = muted; muted = false; if (!playClipNamed(tok[1])) Serial.println("no clip with that name"); muted = m; }
  else if (k == "clips") { Serial.printf("%d clips:", NUM_CLIPS); for (int i = 0; i < NUM_CLIPS; i++) Serial.printf(" %s", CLIPS[i].name); Serial.println(); }
  else if (k == "eye" && n == 2) {
    if (!strcasecmp(tok[1], "fx"))     { eyeFx = !eyeFx; Serial.printf("eye effects %s\n", eyeFx ? "on" : "off"); }
    if (!strcasecmp(tok[1], "boot"))   eyeBootAt = millis();
    if (!strcasecmp(tok[1], "glitch")) eyeGlitchAt = millis();
    const char *mn[EYE_COUNT] = { "normal", "happy", "angry", "scared", "sad", "love", "sleepy", "sleep", "dizzy", "off", "wink",
                                  "surprised", "suspicious", "confused", "stars", "bored", "cry", "ko", "shy", "think" };
    for (int i = 0; i < EYE_COUNT; i++) if (!strcasecmp(tok[1], mn[i])) { eyeMood(i, i == EYE_NORMAL ? 0 : 4000); Serial.printf("eye %s\n", mn[i]); }
  }
  else if (k == "scared" && n == 2) { scaredOn = !strcasecmp(tok[1], "on"); Serial.printf("scared reaction %s\n", scaredOn ? "on" : "off"); }
  else if (k == "mute")    { muted = true;  Serial.println("muted"); }
  else if (k == "unmute")  { muted = false; Serial.println("sound on"); say(S_YES); }
  else if (k == "vol" && n == 2) { sndVolume = constrain(atoi(tok[1]), 0, 10) / 10.0; Serial.printf("volume %d/10\n", atoi(tok[1])); say(S_YES); }
  else {
    // everything else needs walking to stop first
    if (state == WALKING) {
      stopWalk();
      unsigned long t = millis();
      while (state == WALKING) { unsigned long now = millis(); gaitUpdate((now - t) / 1000.0); t = now; delay(20); }
    }
    if      (k == "stand") standUp();
    else if (k == "sit")   sitDown();
    else if (k == "wave")  wave(false);
    else if (k == "wave2") wave(true);
    else if (k == "lay")     layDown();
    else if (k == "flat" || k == "stretchout") stretchFlat();
    else if (k == "dance")   dance();
    else if (k == "pushup")  pushups();
    else if (k == "twist")   twist();
    else if (k == "look")    lookAround();
    else if (k == "stretch") stretch();
    else if (k == "dist")    Serial.printf("sonar: %.0f cm\n", sonarCM());
    else if (k == "follow") {
      if (state != STANDING) { Serial.println("stand first"); }
      else { followMode = true; sayEvent("friend", S_HAPPY, "i will follow you"); Serial.println("follow ON - hold your hand ~20 cm in front of the sonar. Any command stops it."); }
    }
    else if (k == "demo") demoShow();
    else if (k == "hop" || k == "jump") { hop(); if (!interrupted()) { delay(250); hop(); } }   // two hops
    else if (k == "breathe" && n == 2) { breatheOn = !strcasecmp(tok[1], "on"); Serial.printf("breathing %s\n", breatheOn ? "on" : "off"); }
    else if (k == "wavesee" && n == 2) { waveDetect = !strcasecmp(tok[1], "on"); Serial.printf("wave detection %s\n", waveDetect ? "on" : "off"); }
    else if (k == "auto") {
      if (state != STANDING) { Serial.println("stand first"); }
      else { autoMode = true; Serial.printf("auto mode ON - walks around, turns away from things closer than %.0f cm. Any command stops it.\n", SONAR_STOP_CM); }
    }
    else if (k == "relax" || k == "off") {
      sayEvent("bye", -1, nullptr);
      if (state == STANDING) { Serial.println("sitting first so it doesn't fall"); sitDown(); }
      relaxAll();
    }
    else if (k == "out" && n == 2) {                 // how far out the feet stand (tibia in/out)
      float o = (tok[1][0] == '+' || tok[1][0] == '-') ? STAND_OUT + atof(tok[1]) : atof(tok[1]);
      STAND_OUT = constrain(o, 55, 100);
      Serial.printf("feet out %.0f mm\n", STAND_OUT);
      if (state == STANDING) standUp();
    }
    else if (k == "height" && n == 2) {
      float z = (tok[1][0] == '+' || tok[1][0] == '-') ? STAND_Z + atof(tok[1]) : atof(tok[1]);
      STAND_Z = constrain(z, LAY_Z + 10, 120);
      Serial.printf("height %.0f\n", STAND_Z);
      if (state == STANDING) standUp();
    }
    else if (k == "j" && n == 4 && legIndex(tok[1]) >= 0 && jointIndex(tok[2]) >= 0) {
      float t[6][3]; memcpy(t, cur, sizeof(t));
      t[legIndex(tok[1])][jointIndex(tok[2])] = atof(tok[3]);
      moveJoints(t, moveMs);
    }
    else if (k == "p0") {               // calibration check: every joint to 90 (build pose)
      float t[6][3];
      for (int L = 0; L < 6; L++) for (int J = 0; J < 3; J++) t[L][J] = 90;
      moveJoints(t, 1000);
      state = SITTING; laid = false; flat = false;
      Serial.println("p0: all joints 90 -> coxa straight out, femur level, tibia straight down. Adjust trims if not.");
    }
    else if (k == "p") {
      Serial.printf("state %s | gait %s | speed x%.1f | stand out %.0f height %.0f lay %.0f\n",
                    stateName(), tripod ? "tripod" : "ripple", speedMul, STAND_OUT, STAND_Z, LAY_Z);
      Serial.printf("  PCA power dips so far: %d\n", pcaDips);
      for (int L = 0; L < 6; L++) Serial.printf("  %s  %3d %3d %3d\n", LEG_NAME[L], (int)cur[L][0], (int)cur[L][1], (int)cur[L][2]);
    }
    else Serial.println("?? stand sit lay flat w b l r sl sr wl wr bl br x wave wave2 dance pushup twist look stretch auto dist gait ripple|tripod speed 1-3 height <mm> j relax p p0");
  }
}

// =============================== setup / loop ===============================

// ---- power-dip guard: a PCA9685 that browns out wakes up asleep (= limp). Detect it and wake it again.

uint8_t readMode1(uint8_t addr) {
  Wire.beginTransmission(addr); Wire.write(0x00);
  if (Wire.endTransmission(false) != 0) return 0xFF;
  if (Wire.requestFrom(addr, (uint8_t)1) != 1) return 0xFF;
  return Wire.read();
}
void pcaInit(Adafruit_PWMServoDriver &p) { p.begin(); p.setOscillatorFrequency(27000000); p.setPWMFreq(50); }
void pcaGuard() {
  static unsigned long last = 0;
  if (!live || millis() - last < 250) return;
  last = millis();
  const uint8_t addr[2] = { 0x40, 0x41 };
  for (int b = 0; b < 2; b++) {
    uint8_t m = readMode1(addr[b]);
    if (m == 0xFF || (m & 0x10)) {           // no answer, or SLEEP bit set after a reset
      pcaDips++;
      Serial.printf("!! PCA 0x%02X dropped out (power dip #%d) - waking it up again\n", addr[b], pcaDips);
      pcaInit(b ? pcaB : pcaA);
      for (int L = 0; L < 6; L++) for (int J = 0; J < 3; J++) writeJoint(L, J, cur[L][J]);
    }
  }
}


// little noises on its own: snores while lying down, now and then a chirp/hmm when standing idle
void ambientSounds() {
  static unsigned long next = 0, nextFace = 0;
  unsigned long now = millis();
  // when nobody plays with it, it pulls a face now and then (no sound)
  if (state == STANDING && !autoMode && now - lastActive > 12000 && now > nextFace && !eyeMoodUntil) {
    const int faces[5] = { EYE_SUSPICIOUS, EYE_BORED, EYE_THINK, EYE_CONFUSED, EYE_WINK };
    eyeMood(faces[random(0, 5)], 2500 + random(0, 1500));
    nextFace = now + 9000 + random(0, 9000);
  }
  if (now < next) return;
  if (laid && holdPose)              { sayIfQuiet(S_SNORE); next = now + 5000 + random(0, 3000); }
  else if (state == STANDING && !autoMode && now - lastActive > 20000) {
    if (random(0, 2) && !sndBusy) {                                   // half the time: a little phrase
      const char *lines[6] = { "bored", "who", "notabug", "friend", "hungry", "lol" };
      playClipNamed(lines[random(0, 6)]);
    } else {
      const int idle[5] = { S_HMM, S_TALK, S_OOH, S_HAPPY, S_CREAK };
      sayIfQuiet(idle[random(0, 5)]);
    }
    next = now + 15000 + random(0, 15000);
  }
  else next = now + 1000;
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(50);
  Wire.begin(8, 9);
  pinMode(SONAR_TRIG, OUTPUT); pinMode(SONAR_ECHO, INPUT);
  Wire.setClock(400000);
  pcaInit(pcaA); pcaInit(pcaB);
  esp_reset_reason_t rr = esp_reset_reason();
  Serial.printf("\nLast reset: %s\n", rr == ESP_RST_BROWNOUT ? "BROWNOUT - the ESP's power dipped!" :
                rr == ESP_RST_POWERON ? "power on" : rr == ESP_RST_SW ? "software" : rr == ESP_RST_PANIC ? "CRASH" :
                (rr == ESP_RST_INT_WDT || rr == ESP_RST_TASK_WDT || rr == ESP_RST_WDT) ? "watchdog" : "other");
  for (int L = 0; L < 6; L++) for (int J = 0; J < 3; J++) cur[L][J] = 90;
  relaxAll();
  soundBegin();
  eyeBegin();
  sayEvent("startup", S_STARTUP, "servo spidey online");

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_NAME, AP_PASS, 6, 0, 2);   // fixed channel 6, max 2 phones
  WiFi.setSleep(false);                      // no Wi-Fi power saving
  WiFi.setTxPower(WIFI_POWER_11dBm);         // smaller current spikes
  server.on("/", []() { server.send_P(200, "text/html; charset=utf-8", PAGE); });
  server.on("/c", []() {
    String x = server.arg("x");
    pending = x;
    server.send(200, "text/plain", String(x) + "  (" + stateName() + ")");
  });
  server.begin();
  Serial.printf("\nServoSpidey hexapod ready (limp). Phone: Wi-Fi '%s' / '%s' -> http://%s\n",
                AP_NAME, AP_PASS, WiFi.softAPIP().toString().c_str());
  Serial.println("Type: stand | sit | lay | w b l r sl sr wl wr bl br x | wave wave2 dance pushup twist look stretch | auto dist | gait ripple/tripod | speed 1-3 | height | relax | p");
}

unsigned long lastTick = 0;
void loop() {
  pollInputs();
  if (pending.length()) { String c = pending; pending = ""; runCommand(c); }

  unsigned long now = millis();
  if (state == WALKING && now - lastTick >= 20) {
    gaitUpdate((now - lastTick) / 1000.0);
    lastTick = now;
  } else if (state != WALKING) lastTick = now;

  if (state == SITTING && !holdPose && now - lastActive > SIT_RELAX_MS) relaxAll();
  sonarPoll();
  autoUpdate();
  ambientSounds();
  scaredUpdate();
  waveDetectUpdate();
  followUpdate();
  breatheUpdate();
  pcaGuard();
}
