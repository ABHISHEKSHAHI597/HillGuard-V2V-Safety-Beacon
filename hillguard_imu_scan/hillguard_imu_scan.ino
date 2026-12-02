// =============================================================
// HillGuard V2V Safety Beacon - Stage 4, Test A
// I2C scanner + MPU-6050 identity check.
// No library needed (Wire is built into the ESP32 core).
//
// Wiring (MPU-6050 / GY-521 style module):
//   VCC -> ESP32 3V3
//   GND -> ESP32 GND
//   SCL -> ESP32 GPIO22
//   SDA -> ESP32 GPIO21
//   AD0, INT, XDA, XCL -> not connected
//
// LoRa (5,14,18,19,23,26) and GPS (16,17) can stay connected.
// Serial Monitor: 115200 baud
// =============================================================

#include <Wire.h>

#define I2C_SDA 21
#define I2C_SCL 22

const uint8_t REG_WHO_AM_I = 0x75;

int readWhoAmI(uint8_t addr) {
  Wire.beginTransmission(addr);
  Wire.write(REG_WHO_AM_I);
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom((int)addr, 1) != 1) return -1;
  return Wire.read();
}

void scanOnce() {
  Serial.println();
  Serial.println("Scanning I2C bus (SDA=21, SCL=22)...");
  int found = 0;

  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.printf("  Device found at 0x%02X\n", addr);
      found++;

      if (addr == 0x68 || addr == 0x69) {
        int who = readWhoAmI(addr);
        if (who < 0) {
          Serial.println("    WHO_AM_I read failed");
        } else {
          Serial.printf("    WHO_AM_I = 0x%02X -> ", who);
          if (who == 0x68)      Serial.println("MPU-6050 (expected value)");
          else if (who == 0x70) Serial.println("MPU-6500 family chip (clone/variant)");
          else if (who == 0x71) Serial.println("MPU-9250 family chip (clone/variant)");
          else if (who == 0x98) Serial.println("Clone chip reporting 0x98");
          else                  Serial.println("Unknown chip ID - tell me this value");
        }
        Serial.printf("    AD0 pin is %s\n", addr == 0x68 ? "LOW/unconnected (address 0x68)"
                                                         : "HIGH (address 0x69)");
      }
    }
  }

  if (found == 0) {
    Serial.println("  [ERROR] No I2C devices found.");
    Serial.println("  Check: SDA->21, SCL->22 (not swapped), VCC->3V3, GND->GND.");
  } else {
    Serial.printf("  %d device(s) found.\n", found);
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);  // slow and safe for scanning

  Serial.println();
  Serial.println("HillGuard Stage 4 - Test A: I2C scan + MPU-6050 ID");
}

void loop() {
  scanOnce();
  delay(3000);  // rescan every 3 s so you can wiggle wires and watch
}
