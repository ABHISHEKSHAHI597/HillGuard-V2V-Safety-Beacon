// =============================================================
// HillGuard V2V Safety Beacon - Stage 3, Test A
// Raw GPS passthrough: prints exactly what the NEO-6M sends.
// No library needed. LoRa is NOT used in this sketch.
//
// Wiring (ESP32 30-pin dev board):
//   GPS VCC -> ESP32 3V3
//   GPS GND -> ESP32 GND
//   GPS TX  -> ESP32 GPIO16 (RX2)   <- this is the important one
//   GPS RX  -> ESP32 GPIO17 (TX2)
//
// Serial Monitor: 115200 baud
// =============================================================

#define GPS_RX_PIN 16    // ESP32 receives here (connect to GPS TX)
#define GPS_TX_PIN 17    // ESP32 transmits here (connect to GPS RX)
#define GPS_BAUD   9600  // NEO-6M factory default baud rate

unsigned long lastByteTime = 0;
unsigned long lastWarnTime = 0;
bool anyByteSeen = false;

void setup() {
  Serial.begin(115200);
  delay(500);

  // UART2 on GPIO16/17 - does not touch the LoRa SPI pins
  Serial2.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);

  Serial.println();
  Serial.println("HillGuard Stage 3 - Test A: raw GPS output");
  Serial.println("Waiting for data from GPS on GPIO16...");
  lastByteTime = millis();
}

void loop() {
  // Copy every byte from the GPS straight to the Serial Monitor
  while (Serial2.available()) {
    char c = Serial2.read();
    Serial.write(c);
    lastByteTime = millis();
    anyByteSeen = true;
  }

  // Warn if the GPS has been silent for 5 seconds
  if (millis() - lastByteTime > 5000 && millis() - lastWarnTime > 5000) {
    lastWarnTime = millis();
    if (!anyByteSeen) {
      Serial.println("[WARN] No bytes received yet. Check GPS TX -> GPIO16, power, and GND.");
    } else {
      Serial.println("[WARN] GPS went silent for 5 s. Check for loose wires or power.");
    }
  }
}
