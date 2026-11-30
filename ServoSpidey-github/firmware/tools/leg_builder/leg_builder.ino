// ServoSpidey - LEG BUILDER
// Set servos to exact angles while you assemble the legs.
// Type commands in Serial Monitor (115200 baud, "Newline").
// Board: ESP32S3 Dev Module, USB CDC On Boot = Disabled, upload via COM port.

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

// ================= SETTINGS (change these) =================
#define I2C_SDA 8
#define I2C_SCL 9

// Channels: 0-15 = first PCA (0x40), 16-31 = second PCA (0x41)
//                     coxa femur tibia
const char* LEG_NAME[6] = {"fr", "mr", "br", "bl", "ml", "fl"};
int LEG_CH[6][3] = {
  {  0,  1,  2 },   // fr  (PCA 0x40 pins 0, 1, 2)
  {  4,  5,  6 },   // mr  (PCA 0x40 pins 4, 5, 6)
  {  8,  9, 10 },   // br  (PCA 0x40 pins 8, 9, 10)
  { 16, 17, 18 },   // bl  (PCA 0x41 pins 0, 1, 2)
  { 20, 21, 22 },   // ml  (PCA 0x41 pins 4, 5, 6)
  { 24, 25, 26 },   // fl  (PCA 0x41 pins 8, 9, 10)
};

// Build pose (servo degrees). 90/90/90 = coxa straight out, femur level, tibia straight down
int BUILD_POSE[3] = { 90, 90, 90 };

// Safe limits per joint (servo degrees) - same as your calibration
int JMIN[3] = { 45, 40, 45 };
int JMAX[3] = { 135, 165, 180 };

#define SERVO_US_MIN 500     // pulse at 0 degrees
#define SERVO_US_MAX 2500    // pulse at 180 degrees
#define MOVE_SPEED   120.0   // degrees per second (slow = safe)
// ============================================================

Adafruit_PWMServoDriver pca[2] = { Adafruit_PWMServoDriver(0x40), Adafruit_PWMServoDriver(0x41) };
const char* JNAME[3] = {"coxa", "femur", "tibia"};

float cur[32];       // current angle per channel
float tgt[32];       // target angle per channel
bool  active[32];    // channel powered?
unsigned long lastMs = 0;

int jointOfChannel(int ch) {
  for (int l = 0; l < 6; l++) for (int j = 0; j < 3; j++) if (LEG_CH[l][j] == ch) return j;
  return -1;
}

void writeServo(int ch, float deg) {
  int us = SERVO_US_MIN + (int)((SERVO_US_MAX - SERVO_US_MIN) * deg / 180.0f);
  pca[ch / 16].writeMicroseconds(ch % 16, us);
}

void relax(int ch) {
  active[ch] = false;
  pca[ch / 16].setPWM(ch % 16, 0, 4096);   // fully off = limp
}

void setTarget(int ch, int deg) {
  if (ch < 0 || ch > 31) { Serial.println("  bad channel"); return; }
  int j = jointOfChannel(ch);
  if (j >= 0) {
    int c = constrain(deg, JMIN[j], JMAX[j]);
    if (c != deg) Serial.printf("  limit: ch %d %s clamped %d -> %d\n", ch, JNAME[j], deg, c);
    deg = c;
  } else deg = constrain(deg, 0, 180);
  if (!active[ch]) { cur[ch] = deg; active[ch] = true; writeServo(ch, deg); }  // first move: jump
  tgt[ch] = deg;
}

int legIndex(String s) {
  for (int l = 0; l < 6; l++) if (s == LEG_NAME[l]) return l;
  return -1;
}
int jointIndex(String s) {
  if (s == "coxa" || s == "c") return 0;
  if (s == "femur" || s == "f") return 1;
  if (s == "tibia" || s == "t") return 2;
  return -1;
}

void printTable() {
  Serial.println("\n leg | coxa(ch)   | femur(ch)  | tibia(ch)");
  for (int l = 0; l < 6; l++) {
    Serial.printf(" %-3s |", LEG_NAME[l]);
    for (int j = 0; j < 3; j++) {
      int ch = LEG_CH[l][j];
      if (active[ch]) Serial.printf(" %3d (%2d)   |", (int)tgt[ch], ch);
      else            Serial.printf("  off (%2d)  |", ch);
    }
    Serial.println();
  }
}

void help() {
  Serial.println(F(
    "\n=== LEG BUILDER commands ===\n"
    " build              all legs to build pose (90 90 90)\n"
    " all 90             every leg servo to 90\n"
    " coxa 90            all coxas to 90   (also: femur 120, tibia 60)\n"
    " leg fl 90 90 90    one leg: coxa femur tibia\n"
    " j fl femur 100     one joint of one leg\n"
    " only fl            build pose on fl, all other legs limp\n"
    " ch 9 100           raw channel to angle (no limits for unknown channels)\n"
    " find 9             wiggle channel 9 so you can see which servo it is\n"
    " off                all servos limp   |  off fl   one leg limp\n"
    " p                  print table       |  help\n"));
}

void runCommand(String line) {
  line.trim(); line.toLowerCase();
  if (!line.length()) return;
  String w[6]; int n = 0;
  while (line.length() && n < 6) {
    int sp = line.indexOf(' ');
    if (sp < 0) { w[n++] = line; break; }
    w[n++] = line.substring(0, sp); line = line.substring(sp + 1); line.trim();
  }
  Serial.print("> "); for (int i = 0; i < n; i++) { Serial.print(w[i]); Serial.print(' '); } Serial.println();

  if (w[0] == "help" || w[0] == "?") help();
  else if (w[0] == "p") printTable();
  else if (w[0] == "build") {
    for (int l = 0; l < 6; l++) for (int j = 0; j < 3; j++) setTarget(LEG_CH[l][j], BUILD_POSE[j]);
    Serial.println("  build pose: coxa straight out, femur level, tibia straight down");
  }
  else if (w[0] == "all" && n == 2) {
    for (int l = 0; l < 6; l++) for (int j = 0; j < 3; j++) setTarget(LEG_CH[l][j], w[1].toInt());
  }
  else if (jointIndex(w[0]) >= 0 && n == 2) {
    int j = jointIndex(w[0]);
    for (int l = 0; l < 6; l++) setTarget(LEG_CH[l][j], w[1].toInt());
  }
  else if (w[0] == "leg" && n == 5) {
    int l = legIndex(w[1]);
    if (l < 0) { Serial.println("  unknown leg (fl ml bl fr mr br)"); return; }
    for (int j = 0; j < 3; j++) setTarget(LEG_CH[l][j], w[2 + j].toInt());
  }
  else if (w[0] == "j" && n == 4) {
    int l = legIndex(w[1]), j = jointIndex(w[2]);
    if (l < 0 || j < 0) { Serial.println("  use: j fl femur 100"); return; }
    setTarget(LEG_CH[l][j], w[3].toInt());
  }
  else if (w[0] == "only" && n == 2) {
    int l = legIndex(w[1]);
    if (l < 0) { Serial.println("  unknown leg"); return; }
    for (int k = 0; k < 6; k++) for (int j = 0; j < 3; j++) {
      if (k == l) setTarget(LEG_CH[k][j], BUILD_POSE[j]); else relax(LEG_CH[k][j]);
    }
  }
  else if (w[0] == "ch" && n == 3) setTarget(w[1].toInt(), w[2].toInt());
  else if (w[0] == "find" && n == 2) {
    int ch = w[1].toInt();
    if (ch < 0 || ch > 31) { Serial.println("  bad channel"); return; }
    Serial.printf("  wiggling channel %d...\n", ch);
    for (int i = 0; i < 3; i++) { writeServo(ch, 80); delay(250); writeServo(ch, 100); delay(250); }
    writeServo(ch, 90); cur[ch] = tgt[ch] = 90; active[ch] = true;
  }
  else if (w[0] == "off" && n == 1) { for (int ch = 0; ch < 32; ch++) relax(ch); Serial.println("  all limp"); }
  else if (w[0] == "off" && n == 2) {
    int l = legIndex(w[1]);
    if (l >= 0) for (int j = 0; j < 3; j++) relax(LEG_CH[l][j]);
  }
  else Serial.println("  ?? type help");
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Wire.begin(I2C_SDA, I2C_SCL);
  for (int b = 0; b < 2; b++) { pca[b].begin(); pca[b].setOscillatorFrequency(27000000); pca[b].setPWMFreq(50); }
  for (int ch = 0; ch < 32; ch++) { cur[ch] = tgt[ch] = 90; relax(ch); }
  Serial.println("\nServoSpidey LEG BUILDER - all servos start limp.");
  help();
  printTable();
  lastMs = millis();
}

String buf;
void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') { if (buf.length()) runCommand(buf); buf = ""; }
    else buf += c;
  }
  unsigned long now = millis();
  float dt = (now - lastMs) / 1000.0f;
  if (dt >= 0.02f) {
    lastMs = now;
    float step = MOVE_SPEED * dt;
    for (int ch = 0; ch < 32; ch++) {
      if (!active[ch] || cur[ch] == tgt[ch]) continue;
      float d = tgt[ch] - cur[ch];
      cur[ch] += constrain(d, -step, step);
      writeServo(ch, cur[ch]);
    }
  }
}
