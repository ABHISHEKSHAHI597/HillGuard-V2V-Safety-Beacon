// HillGuard - Stage 2 LoRa RECEIVER (known-good test)
// Upload to PROTOTYPE 1.  Serial Monitor: 115200
#include <SPI.h>
#include <LoRa.h>

#define LORA_SS   5
#define LORA_RST  14
#define LORA_DIO0 26

void setup() {
  Serial.begin(115200);
  delay(500);
  LoRa.setPins(LORA_SS, LORA_RST, LORA_DIO0);
  if (!LoRa.begin(433E6)) {
    Serial.println("LoRa initialization failed!");
    while (true) delay(1000);
  }
  Serial.println("Prototype 1: LoRa receiver ready");
}

void loop() {
  int packetSize = LoRa.parsePacket();
  if (packetSize) {
    String message = "";
    while (LoRa.available()) message += (char)LoRa.read();
    Serial.print("Received: ");
    Serial.print(message);
    Serial.print("   RSSI: ");
    Serial.println(LoRa.packetRssi());
  }
}
