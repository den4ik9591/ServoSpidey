// ServoSpidey - I2C scanner (ESP32-S3, SDA 8 / SCL 9)
// Expect: 0x40 (PCA left), 0x41 (PCA right, A0 bridged), 0x70 (PCA all-call), 0x68 (MPU6050 if connected)
#include <Wire.h>

#define I2C_SDA 8
#define I2C_SCL 9

void setup() {
  Serial.begin(115200);
  delay(500);
  Wire.begin(I2C_SDA, I2C_SCL);
  Serial.println("\nI2C scanner on SDA 8 / SCL 9");
}

void loop() {
  int found = 0;
  Serial.println("Scanning...");
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.printf("  found 0x%02X", addr);
      if (addr == 0x40) Serial.print("  <- PCA9685 #1");
      if (addr == 0x41) Serial.print("  <- PCA9685 #2");
      if (addr == 0x70) Serial.print("  <- PCA all-call (normal)");
      if (addr == 0x68) Serial.print("  <- MPU6050");
      Serial.println();
      found++;
    }
  }
  if (!found) Serial.println("  No devices found - check SDA/SCL/3.3V/GND wires to the PCA");
  Serial.println();
  delay(3000);
}
