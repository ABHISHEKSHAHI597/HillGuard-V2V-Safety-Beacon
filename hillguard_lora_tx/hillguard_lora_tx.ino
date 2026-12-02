// =============================================================
// HillGuard - Stage 2 LoRa TRANSMITTER (known-good test, MOSI moved to D13)
//
// Wiring for the RA-02:
//   SCK  -> D18
//   MISO -> D19
//   MOSI -> D13   (moved from D23)
//   NSS  -> D5
//   RST  -> D14
//   DIO0 -> D26
//   VCC  -> 3V3, GND -> GND, antenna attached
//
// Serial Monitor: 115200 baud.
// Expected: "LoRa transmitter ready", then one "Message sent ... (took X ms)"
// line per second, with X around 1-80 ms and no restarts.
//
// NOTE: the LoRa library calls SPI.begin() with no arguments, which resets
// SPI to the default pins. This sketch sets the SPI pins itself, so the
// library's SPI.begin() must be disabled once (see the setup guide).
// =============================================================

#include <SPI.h>
#include <LoRa.h>

#define LORA_SCK   18
#define LORA_MISO  19
#define LORA_MOSI  13    // moved from D23
#define LORA_SS    5
#define LORA_RST   14
#define LORA_DIO0  26
#define LORA_FREQ  433E6
#define LORA_SYNC  0x48

unsigned long counter = 0;

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println();
  Serial.println("HillGuard Stage 2 LoRa TX - MOSI on D13");

  // Set the SPI pins ourselves, before LoRa.begin()
  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_SS);

  LoRa.setPins(LORA_SS, LORA_RST, LORA_DIO0);
  while (!LoRa.begin(LORA_FREQ)) {
    Serial.println("[ERROR] LoRa init failed - check RA-02 wiring (MOSI on D13). Retrying...");
    delay(1000);
  }
  LoRa.setSyncWord(LORA_SYNC);
  LoRa.enableCrc();
  Serial.println("LoRa transmitter ready");
}

void loop() {
  counter++;
  char msg[32];
  snprintf(msg, sizeof(msg), "HILLGUARD_TEST_%lu", counter);

  unsigned long t0 = millis();
  LoRa.beginPacket();
  LoRa.print(msg);
  LoRa.endPacket();                 // blocks until sent
  unsigned long took = millis() - t0;

  Serial.printf("Message sent: %s  (took %lu ms)\n", msg, took);
  delay(1000);
}
