// ServoSpidey - Screen + Sonar test
// Round GC9A01 screen shows an eye that reacts to the sonar distance.
// Closer = red iris + small pupil, far = blue iris + big pupil.
// Board: ESP32S3 Dev Module, USB CDC On Boot = Disabled, PSRAM = OPI, upload via COM (UART) port

#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_GC9A01A.h>

// ================= PINS =================
#define TFT_SCK     12   // screen SCL
#define TFT_MOSI    11   // screen SDA
#define TFT_DC      13
#define TFT_CS      10
#define TFT_RST     14
#define SONAR_TRIG   4
#define SONAR_ECHO   5

// ================= SETTINGS =================
#define SCREEN_ROTATION 3    // 0-3, change if the eye/text is upside down
#define NEAR_CM        15    // closer than this = red "alert" eye
#define MID_CM         50    // closer than this = orange
#define FAR_CM        100    // anything further counts as far

Adafruit_GC9A01A tft(TFT_CS, TFT_DC, TFT_RST);

const int CX = 120, CY = 120;
int lastPupil = -1;
uint16_t lastIris = 0;
int lastShown = -999;
float smooth = -1;

float readCM() {
  digitalWrite(SONAR_TRIG, LOW);  delayMicroseconds(2);
  digitalWrite(SONAR_TRIG, HIGH); delayMicroseconds(10);
  digitalWrite(SONAR_TRIG, LOW);
  unsigned long t = pulseIn(SONAR_ECHO, HIGH, 25000);   // ~4 m max
  if (t == 0) return -1;                                // no echo
  return t * 0.0343f / 2.0f;
}

void drawEye(int pupil, uint16_t iris) {
  tft.fillCircle(CX, CY, 62, iris);                                   // iris
  tft.fillCircle(CX, CY, pupil, GC9A01A_BLACK);                       // pupil
  tft.fillCircle(CX + pupil / 3, CY - pupil / 3, max(3, pupil / 5), GC9A01A_WHITE); // shine
}

void drawText(int d) {
  tft.fillRect(60, 190, 120, 26, GC9A01A_WHITE);
  tft.setTextColor(GC9A01A_BLACK);
  tft.setTextSize(2);
  char buf[16];
  if (d < 0) snprintf(buf, sizeof buf, "---");
  else       snprintf(buf, sizeof buf, "%d cm", d);
  int16_t x1, y1; uint16_t w, h;
  tft.getTextBounds(buf, 0, 0, &x1, &y1, &w, &h);
  tft.setCursor(CX - w / 2, 196);
  tft.print(buf);
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\nServoSpidey screen + sonar test");

  pinMode(SONAR_TRIG, OUTPUT);
  pinMode(SONAR_ECHO, INPUT);

  SPI.begin(TFT_SCK, -1, TFT_MOSI, TFT_CS);
  tft.begin();
  tft.setRotation(SCREEN_ROTATION);

  // colour test: you should see red, green, blue, then the eye
  uint16_t cols[3] = {GC9A01A_RED, GC9A01A_GREEN, GC9A01A_BLUE};
  const char* names[3] = {"RED", "GREEN", "BLUE"};
  for (int i = 0; i < 3; i++) {
    tft.fillScreen(cols[i]);
    Serial.printf("Screen should be %s\n", names[i]);
    delay(400);
  }

  tft.fillScreen(GC9A01A_BLACK);
  tft.fillCircle(CX, CY, 118, GC9A01A_WHITE);   // eye white
  drawEye(30, 0x8410);
  drawText(-1);
  Serial.println("Move your hand in front of the sonar...");
}

void loop() {
  float d = readCM();

  if (d > 0 && d < 400) smooth = (smooth < 0) ? d : smooth * 0.6f + d * 0.4f;
  else smooth = -1;

  int pupil;
  uint16_t iris;
  if (smooth < 0) {                 // nothing detected
    pupil = 30; iris = 0x8410;      // grey
  } else {
    int c = constrain((int)smooth, NEAR_CM, FAR_CM);
    pupil = map(c, NEAR_CM, FAR_CM, 14, 42);
    if (smooth < NEAR_CM)      iris = GC9A01A_RED;
    else if (smooth < MID_CM)  iris = 0xFD20;   // orange
    else                       iris = 0x2B5F;   // spidey blue
  }

  if (abs(pupil - lastPupil) >= 2 || iris != lastIris) {
    drawEye(pupil, iris);
    lastPupil = pupil; lastIris = iris;
  }

  int shown = (smooth < 0) ? -1 : (int)(smooth + 0.5f);
  if (shown != lastShown) {
    drawText(shown);
    lastShown = shown;
  }

  if (d < 0) Serial.println("no echo");
  else       Serial.printf("%.1f cm\n", d);

  delay(70);   // sonar needs ~60 ms between pings
}
