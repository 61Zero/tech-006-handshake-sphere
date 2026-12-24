// SPDX-License-Identifier: MIT
// Tech-006 Handshake-Sphere | I2C Wiring Check (61Zero Laboratory)
#include <Wire.h>

void setup() {
  Serial.begin(230400);
  Wire.begin(21, 22);
  Wire.setClock(400000);
  delay(1000);
  Serial.println("=== 61ZERO TECH-006 I2C SCANNER ===");
  uint8_t addrs[3] = {0x4A, 0x4B, 0x0C};
  const char* names[3] = {"Base IMU (Shoulder)", "Wrist IMU (Hand)", "Tactile Sphere (MLX90393)"};
  for (int i = 0; i < 3; i++) {
    Wire.beginTransmission(addrs[i]);
    bool ok = (Wire.endTransmission() == 0);
    Serial.printf("0x%02X [%s]: %s\n", addrs[i], names[i], ok ? "OK" : "NOT FOUND");
  }
}

void loop() {}
