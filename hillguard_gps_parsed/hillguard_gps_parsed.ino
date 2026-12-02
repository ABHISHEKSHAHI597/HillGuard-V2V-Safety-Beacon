// =============================================================
// HillGuard V2V Safety Beacon - Stage 3, Test B
// Parsed GPS data with validity, staleness and quality checks.
// LoRa is NOT used in this sketch.
//
// Library: "TinyGPSPlus" by Mikal Hart
//   (Arduino IDE -> Library Manager -> search TinyGPSPlus)
//
// Wiring: same as Test A
//   GPS VCC -> 3V3, GPS GND -> GND,
//   GPS TX -> GPIO16 (RX2), GPS RX -> GPIO17 (TX2)
//
// Serial Monitor: 115200 baud
// =============================================================

#include <TinyGPSPlus.h>

#define GPS_RX_PIN 16
#define GPS_TX_PIN 17
#define GPS_BAUD   9600

const unsigned long PRINT_INTERVAL_MS = 1000;  // print once per second
const unsigned long STALE_LIMIT_MS    = 2000;  // fix older than this = STALE
const double        MIN_SPEED_FOR_COURSE_KMPH = 5.0;  // starting value; heading is noise below this

TinyGPSPlus gps;
unsigned long lastPrint = 0;

void printStatus();

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial2.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);

  Serial.println();
  Serial.println("HillGuard Stage 3 - Test B: parsed GPS");
  Serial.println("Go outdoors / near an open window. First fix can take minutes.");
}

void loop() {
  // Feed every incoming byte to the parser
  while (Serial2.available()) {
    gps.encode(Serial2.read());
  }

  if (millis() - lastPrint >= PRINT_INTERVAL_MS) {
    lastPrint = millis();
    printStatus();
  }
}

void printStatus() {
  Serial.println("----------------------------------------");
  Serial.printf("Uptime: %lu s\n", (unsigned long)(millis() / 1000));

  // ---- 1. Is the GPS talking to us at all? ----
  Serial.printf("Chars: %lu | Good sentences: %lu | Bad checksum: %lu\n",
                (unsigned long)gps.charsProcessed(),
                (unsigned long)gps.passedChecksum(),
                (unsigned long)gps.failedChecksum());

  if (millis() > 5000 && gps.charsProcessed() < 10) {
    Serial.println("[ERROR] No GPS data. Check GPS TX -> GPIO16, power and GND.");
    return;
  }

  // ---- 2. Satellite count and HDOP (accuracy indicator) ----
  int sats = gps.satellites.isValid() ? (int)gps.satellites.value() : 0;
  Serial.printf("Satellites in use: %d\n", sats);

  if (gps.hdop.isValid()) {
    Serial.printf("HDOP: %.2f  (lower is better; under ~2 is good)\n", gps.hdop.hdop());
  } else {
    Serial.println("HDOP: not available");
  }

  // ---- 3. Position fix: NO FIX / STALE / VALID ----
  if (!gps.location.isValid()) {
    Serial.println("Fix: NO FIX (still searching for satellites)");
    return;
  }

  unsigned long age = gps.location.age();
  if (age > STALE_LIMIT_MS) {
    Serial.printf("Fix: STALE (last position is %lu ms old - do not trust)\n", age);
  } else {
    Serial.printf("Fix: VALID (age %lu ms)\n", age);
  }

  Serial.printf("Lat: %.6f   Lng: %.6f\n", gps.location.lat(), gps.location.lng());

  // ---- 4. Altitude ----
  if (gps.altitude.isValid()) {
    Serial.printf("Altitude: %.1f m\n", gps.altitude.meters());
  } else {
    Serial.println("Altitude: not available");
  }

  // ---- 5. Speed and heading ----
  double speedKmph = gps.speed.isValid() ? gps.speed.kmph() : -1.0;
  if (speedKmph >= 0) {
    Serial.printf("Speed: %.1f km/h\n", speedKmph);
  } else {
    Serial.println("Speed: not available");
  }

  if (gps.course.isValid() && speedKmph >= MIN_SPEED_FOR_COURSE_KMPH) {
    Serial.printf("Heading: %.1f deg (0 = North, 90 = East)\n", gps.course.deg());
  } else {
    Serial.println("Heading: unreliable (not moving fast enough)");
  }

  // ---- 6. Date and time (UTC; IST = UTC + 5:30) ----
  if (gps.date.isValid() && gps.time.isValid()) {
    Serial.printf("UTC: %04d-%02d-%02d %02d:%02d:%02d\n",
                  gps.date.year(), gps.date.month(), gps.date.day(),
                  gps.time.hour(), gps.time.minute(), gps.time.second());
  } else {
    Serial.println("UTC: not available");
  }
}
