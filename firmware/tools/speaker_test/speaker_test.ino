// ServoSpidey - speaker test (MAX98357A I2S amp)
// Wiring: BCLK -> GPIO15, LRC -> GPIO16, DIN -> GPIO17, VIN -> 5V logic, GND -> GND
// Needs ESP32 Arduino core 3.x (uses the built-in ESP_I2S library).
// Type in Serial Monitor (115200): beep | chirp | siren | hiss | tune | vol 1-10

#include <ESP_I2S.h>

#define I2S_BCLK 15
#define I2S_LRC  16
#define I2S_DOUT 17
#define RATE 22050

I2SClass i2s;
float volume = 0.3;          // 0.0 - 1.0 (start quiet!)
int16_t buf[256];

// play a tone that slides from f1 to f2 Hz over ms milliseconds
void tone2(float f1, float f2, int ms) {
  int total = RATE * ms / 1000;
  static float phase = 0;
  for (int done = 0; done < total; ) {
    int n = min(256, total - done);
    for (int i = 0; i < n; i++) {
      float k = (float)(done + i) / total;
      float f = f1 + (f2 - f1) * k;
      phase += 2 * PI * f / RATE;
      if (phase > 2 * PI) phase -= 2 * PI;
      float env = min(1.0f, min(k * 20, (1 - k) * 20));      // soft start/stop, no clicks
      buf[i] = (int16_t)(sin(phase) * 32000 * volume * env);
    }
    i2s.write((uint8_t *)buf, n * 2);
    done += n;
  }
}

void silence(int ms) {
  memset(buf, 0, sizeof(buf));
  int total = RATE * ms / 1000;
  for (int done = 0; done < total; done += 256) i2s.write((uint8_t *)buf, min(256, total - done) * 2);
}

void noise(int ms) {                       // spider hiss
  int total = RATE * ms / 1000;
  for (int done = 0; done < total; ) {
    int n = min(256, total - done);
    for (int i = 0; i < n; i++) {
      float k = (float)(done + i) / total;
      float env = min(1.0f, (1 - k) * 3);
      buf[i] = (int16_t)((random(-32000, 32000)) * volume * 0.6 * env);
    }
    i2s.write((uint8_t *)buf, n * 2);
    done += n;
  }
}

void beep()  { tone2(1000, 1000, 150); silence(50); }
void chirp() { tone2(800, 2400, 90); tone2(2400, 1400, 70); silence(60); tone2(1200, 2800, 80); silence(50); }
void siren() { for (int i = 0; i < 3; i++) { tone2(600, 1200, 300); tone2(1200, 600, 300); } }
void tune()  {
  const float n[] = { 523, 659, 784, 1047, 784, 1047 };
  const int   d[] = { 150, 150, 150, 300, 150, 400 };
  for (int i = 0; i < 6; i++) { tone2(n[i], n[i], d[i]); silence(30); }
}

void setup() {
  Serial.begin(115200);
  delay(300);
  i2s.setPins(I2S_BCLK, I2S_LRC, I2S_DOUT);
  if (!i2s.begin(I2S_MODE_STD, RATE, I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO)) {
    Serial.println("I2S failed to start - check the ESP32 core is version 3.x");
    while (true) delay(1000);
  }
  Serial.println("\nSpeaker test ready. Commands: beep chirp siren hiss tune vol 1-10");
  chirp();
}

void loop() {
  if (!Serial.available()) return;
  String c = Serial.readStringUntil('\n'); c.trim(); c.toLowerCase();
  if (c == "beep") beep();
  else if (c == "chirp") chirp();
  else if (c == "siren") siren();
  else if (c == "hiss") noise(600);
  else if (c == "tune") tune();
  else if (c.startsWith("vol ")) { volume = constrain(c.substring(4).toInt(), 1, 10) / 10.0; Serial.printf("volume %.1f\n", volume); beep(); }
  else Serial.println("beep chirp siren hiss tune vol 1-10");
}
