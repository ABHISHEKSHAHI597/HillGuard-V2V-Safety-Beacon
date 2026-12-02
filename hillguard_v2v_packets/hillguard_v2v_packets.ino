// =============================================================
// HillGuard V2V Safety Beacon - Stage 5, Step 1
// Vehicle-state packets over LoRa (GPS only; IMU added in a later step).
//
// The SAME sketch runs on both prototypes. Only MY_ID changes:
//   Prototype 1 -> #define MY_ID 1
//   Prototype 2 -> #define MY_ID 2
//
// Every ~1 s each prototype:
//   - SENDS its own state: ID, sequence number, GPS position, speed,
//     heading, satellites, HDOP, fix age, validity flags  (30-byte packet)
//   - RECEIVES the other prototype's packets and checks them:
//       wrong size / wrong marker / bad checksum -> MALFORMED (rejected)
//       same sequence number again              -> DUPLICATE (ignored)
//       older sequence number                    -> OUT-OF-ORDER (ignored)
//       sequence numbers skipped                 -> counted as LOST
//       sender's GPS invalid or older than 2 s   -> STALE (not usable)
//       nothing heard for 3 s                    -> LINK LOST warning
//   - Every 10 s prints delivery statistics.
//
// Wiring (unchanged): LoRa SS 5, RST 14, DIO0 26, SCK 18, MISO 19, MOSI 23
//                     GPS TX -> GPIO16, GPS RX -> GPIO17
// Libraries: "LoRa" by Sandeep Mistry, "TinyGPSPlus" by Mikal Hart
// Board: NodeMCU-32S. Serial Monitor: 115200 baud.
// =============================================================

#include <SPI.h>
#include <LoRa.h>
#include <TinyGPSPlus.h>
#include <math.h>

// ================= SET THIS FOR EACH PROTOTYPE =================
#define MY_ID 2      // 1 = Prototype 1, 2 = Prototype 2
// ===============================================================

#define LORA_SS    5
#define LORA_RST   14
#define LORA_DIO0  26
#define LORA_FREQ  433E6
#define LORA_SYNC  0x48  // both prototypes must use the same value

#define GPS_RX_PIN 16
#define GPS_TX_PIN 17
#define GPS_BAUD   9600

const unsigned long TX_INTERVAL_MS    = 1000;   // send once per second...
const unsigned long TX_JITTER_MS      = 200;    // ...plus 0-200 ms random, so the two don't collide every time
const unsigned long GPS_STALE_MS      = 2000;   // GPS fix older than this is not trusted
const unsigned long PEER_TIMEOUT_MS   = 3000;   // no packet for this long = link lost
const unsigned long STATS_INTERVAL_MS = 10000;
const double        MIN_SPEED_FOR_HEADING_KMPH = 5.0;

// ---------------- packet format (30 bytes) ----------------
const uint8_t PKT_MAGIC   = 0xA7;   // "this is a HillGuard packet"
const uint8_t PKT_VERSION = 1;

const uint8_t F_GPS_VALID     = 0x01;  // a position fix exists
const uint8_t F_GPS_FRESH     = 0x02;  // fix is newer than GPS_STALE_MS
const uint8_t F_HEADING_VALID = 0x04;  // moving fast enough for heading to mean something

struct __attribute__((packed)) StatePacket {
  uint8_t  magic;
  uint8_t  version;
  uint8_t  vehicleId;
  uint8_t  flags;
  uint16_t seq;          // increases by 1 every packet
  uint32_t utcMsOfDay;   // GPS time of the fix, ms since 00:00 UTC (0 = unknown)
  int32_t  latE7;        // latitude  x 10^7
  int32_t  lonE7;        // longitude x 10^7
  int16_t  altM;         // altitude, metres
  uint16_t speedCms;     // speed, cm/s
  uint16_t headingCdeg;  // heading, 0.01 degree (0-35999)
  uint8_t  sats;
  uint8_t  hdopX10;      // HDOP x 10 (255 = unknown)
  uint16_t fixAgeMs;     // how old the fix was when sent (65535 = none)
  uint16_t crc;          // CRC-16 of all bytes above
};
static_assert(sizeof(StatePacket) == 30, "StatePacket must be 30 bytes");

// ---------------- per-peer tracking ----------------
struct PeerInfo {
  bool          seen = false;
  bool          linkLost = false;
  uint16_t      lastSeq = 0;
  unsigned long lastRxMs = 0;
  StatePacket   last;
  int           lastRssi = 0;
  float         lastSnr = 0;
  // stats (reset every STATS_INTERVAL_MS window, plus totals)
  unsigned long rx = 0, lost = 0, dup = 0, ooo = 0, stale = 0;
  unsigned long totRx = 0, totLost = 0, totDup = 0, totOoo = 0, totStale = 0;
  long          rssiSum = 0;
  float         snrSum = 0;
};
const int MAX_ID = 8;
PeerInfo peers[MAX_ID];

TinyGPSPlus gps;
unsigned long radioReinits = 0, totRadioReinits = 0, lastRadioCheckMs = 0;
uint16_t mySeq = 0;
unsigned long nextTxMs = 0;
unsigned long lastStatsMs = 0;
unsigned long lastAirtimeUs = 0;
unsigned long txCount = 0, malformed = 0, totMalformed = 0;

// ---------------- helpers ----------------
uint16_t crc16(const uint8_t *data, size_t len) {   // CRC-16/CCITT-FALSE
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= (uint16_t)data[i] << 8;
    for (int b = 0; b < 8; b++) crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : (crc << 1);
  }
  return crc;
}

double toRad(double d) { return d * PI / 180.0; }

// Great-circle distance in metres
double distanceM(double lat1, double lon1, double lat2, double lon2) {
  double dLat = toRad(lat2 - lat1), dLon = toRad(lon2 - lon1);
  double a = sin(dLat / 2) * sin(dLat / 2) +
             cos(toRad(lat1)) * cos(toRad(lat2)) * sin(dLon / 2) * sin(dLon / 2);
  return 6371000.0 * 2 * atan2(sqrt(a), sqrt(1 - a));
}

// Bearing from point 1 to point 2, degrees (0 = North, 90 = East)
double bearingDeg(double lat1, double lon1, double lat2, double lon2) {
  double y = sin(toRad(lon2 - lon1)) * cos(toRad(lat2));
  double x = cos(toRad(lat1)) * sin(toRad(lat2)) -
             sin(toRad(lat1)) * cos(toRad(lat2)) * cos(toRad(lon2 - lon1));
  double b = atan2(y, x) * 180.0 / PI;
  return b < 0 ? b + 360.0 : b;
}

// ---------------- radio health ----------------
// Reads one RA-02 register directly over SPI.
uint8_t radioReadReg(uint8_t reg) {
  SPI.beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0));
  digitalWrite(LORA_SS, LOW);
  SPI.transfer(reg & 0x7F);
  uint8_t v = SPI.transfer(0x00);
  digitalWrite(LORA_SS, HIGH);
  SPI.endTransaction();
  return v;
}

bool initRadio() {
  LoRa.setPins(LORA_SS, LORA_RST, LORA_DIO0);
  if (!LoRa.begin(LORA_FREQ)) return false;
  LoRa.setSyncWord(LORA_SYNC);
  LoRa.enableCrc();
  return true;
}

// A loose VCC/GND wire can reset the RA-02 for a moment. After that it
// forgets LoRa mode and our sync word, and silently stops sending/receiving.
// Check:  version register = 0x12, LoRa mode bit set, sync word = ours.
bool radioHealthy(const char **why) {
  uint8_t ver  = radioReadReg(0x42);
  uint8_t mode = radioReadReg(0x01);
  uint8_t sync = radioReadReg(0x39);
  if (ver != 0x12)        { *why = "not responding on SPI (version != 0x12)"; return false; }
  if (!(mode & 0x80))     { *why = "left LoRa mode (it was reset)";           return false; }
  if (sync != LORA_SYNC)  { *why = "lost its settings (sync word changed)";   return false; }
  return true;
}

void recoverRadio(const char *why) {
  radioReinits++; totRadioReinits++;
  Serial.printf("[RADIO] Problem: %s. Re-initialising...\n", why);
  for (int attempt = 1; attempt <= 5; attempt++) {
    if (initRadio()) {
      Serial.printf("[RADIO] Recovered on attempt %d.\n", attempt);
      return;
    }
    delay(200);
  }
  Serial.println("[RADIO] Recovery FAILED - check RA-02 wiring (VCC, GND, SCK, MISO, MOSI, NSS, RST).");
}

bool myGpsFresh() {
  return gps.location.isValid() && gps.location.age() <= GPS_STALE_MS;
}

// ---------------- build and send our state ----------------
void sendState() {
  StatePacket p;
  memset(&p, 0, sizeof(p));
  p.magic = PKT_MAGIC;
  p.version = PKT_VERSION;
  p.vehicleId = MY_ID;
  p.seq = mySeq++;

  bool valid = gps.location.isValid();
  unsigned long age = valid ? gps.location.age() : 0xFFFFFFFFUL;
  if (valid)                 p.flags |= F_GPS_VALID;
  if (valid && age <= GPS_STALE_MS) p.flags |= F_GPS_FRESH;

  if (valid) {
    p.latE7 = (int32_t)llround(gps.location.lat() * 1e7);
    p.lonE7 = (int32_t)llround(gps.location.lng() * 1e7);
  }
  if (gps.altitude.isValid()) {
    double alt = gps.altitude.meters();
    p.altM = (int16_t)constrain(lround(alt), -32000L, 32000L);
  }
  double kmph = gps.speed.isValid() ? gps.speed.kmph() : 0.0;
  if (gps.speed.isValid()) p.speedCms = (uint16_t)constrain(lround(gps.speed.mps() * 100.0), 0L, 65535L);
  if (gps.course.isValid() && kmph >= MIN_SPEED_FOR_HEADING_KMPH) {
    p.flags |= F_HEADING_VALID;
    p.headingCdeg = (uint16_t)(lround(gps.course.deg() * 100.0) % 36000);
  }
  p.sats = gps.satellites.isValid() ? (uint8_t)min((uint32_t)255, gps.satellites.value()) : 0;
  p.hdopX10 = gps.hdop.isValid() ? (uint8_t)min(255L, lround(gps.hdop.hdop() * 10.0)) : 255;
  p.fixAgeMs = valid ? (uint16_t)min(65535UL, age) : 65535;
  if (gps.time.isValid()) {
    p.utcMsOfDay = ((uint32_t)gps.time.hour() * 3600UL + gps.time.minute() * 60UL + gps.time.second()) * 1000UL
                   + gps.time.centisecond() * 10UL;
  }
  p.crc = crc16((uint8_t *)&p, sizeof(p) - 2);

  unsigned long t0 = micros();
  LoRa.beginPacket();
  LoRa.write((uint8_t *)&p, sizeof(p));
  LoRa.endPacket();               // blocks until sent
  lastAirtimeUs = micros() - t0;
  txCount++;

  // A 30-byte packet takes ~73 ms at these settings. Much shorter or longer
  // means the radio did not really transmit it.
  bool txSuspicious = (lastAirtimeUs < 50000UL || lastAirtimeUs > 300000UL);

  Serial.printf("TX  id=%d seq=%u  GPS=%s sats=%u hdop=%.1f age=%ums  airtime=%.1fms\n",
                MY_ID, p.seq,
                (p.flags & F_GPS_FRESH) ? "FRESH" : (p.flags & F_GPS_VALID) ? "STALE" : "NOFIX",
                p.sats, p.hdopX10 == 255 ? -1.0 : p.hdopX10 / 10.0,
                p.fixAgeMs, lastAirtimeUs / 1000.0);

  if (txSuspicious) {
    const char *why = nullptr;
    if (!radioHealthy(&why)) recoverRadio(why);
    else recoverRadio("abnormal transmit time");
  }
}

// ---------------- receive and check ----------------
void handlePacket(int size) {
  int rssi = LoRa.packetRssi();
  float snr = LoRa.packetSnr();

  if (size != (int)sizeof(StatePacket)) {
    while (LoRa.available()) LoRa.read();
    malformed++; totMalformed++;
    Serial.printf("RX  [MALFORMED] wrong size %d bytes (expected %d)  rssi=%d\n",
                  size, (int)sizeof(StatePacket), rssi);
    return;
  }

  StatePacket p;
  uint8_t *b = (uint8_t *)&p;
  for (int i = 0; i < size; i++) b[i] = LoRa.read();

  if (p.magic != PKT_MAGIC || p.version != PKT_VERSION) {
    malformed++; totMalformed++;
    Serial.printf("RX  [MALFORMED] unknown marker/version  rssi=%d\n", rssi);
    return;
  }
  if (crc16(b, sizeof(p) - 2) != p.crc) {
    malformed++; totMalformed++;
    Serial.printf("RX  [MALFORMED] checksum mismatch  rssi=%d\n", rssi);
    return;
  }
  if (p.vehicleId == MY_ID || p.vehicleId == 0 || p.vehicleId >= MAX_ID) {
    malformed++; totMalformed++;
    Serial.printf("RX  [MALFORMED] bad vehicle id %u (is the other board also MY_ID %d?)\n",
                  p.vehicleId, MY_ID);
    return;
  }

  PeerInfo &pr = peers[p.vehicleId];
  unsigned long now = millis();

  // ---- sequence checks ----
  if (pr.seen) {
    uint16_t diff = (uint16_t)(p.seq - pr.lastSeq);
    bool senderRestarted = (now - pr.lastRxMs > PEER_TIMEOUT_MS) && diff >= 32768;
    if (diff == 0) {
      pr.dup++; pr.totDup++;
      Serial.printf("RX  id=%u seq=%u [DUPLICATE] ignored\n", p.vehicleId, p.seq);
      return;
    } else if (diff >= 32768 && !senderRestarted) {
      pr.ooo++; pr.totOoo++;
      Serial.printf("RX  id=%u seq=%u [OUT-OF-ORDER] older than %u, ignored\n",
                    p.vehicleId, p.seq, pr.lastSeq);
      return;
    } else if (senderRestarted) {
      Serial.printf("RX  id=%u restarted (seq %u -> %u), resyncing\n", p.vehicleId, pr.lastSeq, p.seq);
    } else if (diff > 1) {
      pr.lost += diff - 1; pr.totLost += diff - 1;
      Serial.printf("RX  id=%u [LOST %u packet(s)] between seq %u and %u\n",
                    p.vehicleId, diff - 1, pr.lastSeq, p.seq);
    }
  }

  if (pr.linkLost) {
    Serial.printf("[LINK] Vehicle %u is back (silent for %.1f s)\n",
                  p.vehicleId, (now - pr.lastRxMs) / 1000.0);
    pr.linkLost = false;
  }

  pr.seen = true;
  pr.lastSeq = p.seq;
  pr.lastRxMs = now;
  pr.last = p;
  pr.lastRssi = rssi;
  pr.lastSnr = snr;
  pr.rx++; pr.totRx++;
  pr.rssiSum += rssi;
  pr.snrSum += snr;

  // ---- data freshness ----
  bool fresh = (p.flags & F_GPS_FRESH) && (p.flags & F_GPS_VALID);
  if (!fresh) { pr.stale++; pr.totStale++; }

  // Age of the position information when we receive it:
  // fix age at the sender + time on air (same length packet, so our own airtime is a good estimate)
  float infoAgeMs = (p.fixAgeMs == 65535) ? -1 : p.fixAgeMs + lastAirtimeUs / 1000.0;

  Serial.printf("RX  id=%u seq=%u  rssi=%d snr=%.1f  GPS=%s",
                p.vehicleId, p.seq, rssi, snr,
                fresh ? "FRESH" : (p.flags & F_GPS_VALID) ? "STALE" : "NOFIX");

  if (p.flags & F_GPS_VALID) {
    double lat = p.latE7 / 1e7, lon = p.lonE7 / 1e7;
    Serial.printf("  lat=%.6f lon=%.6f alt=%dm  spd=%.1fkm/h hdg=",
                  lat, lon, p.altM, p.speedCms * 0.036);
    if (p.flags & F_HEADING_VALID) Serial.printf("%.1f", p.headingCdeg / 100.0);
    else                           Serial.print("--");
    Serial.printf("  sats=%u hdop=%.1f  infoAge~%.0fms", p.sats,
                  p.hdopX10 == 255 ? -1.0 : p.hdopX10 / 10.0, infoAgeMs);

    if (fresh && myGpsFresh()) {
      double d = distanceM(gps.location.lat(), gps.location.lng(), lat, lon);
      double br = bearingDeg(gps.location.lat(), gps.location.lng(), lat, lon);
      Serial.printf("  | dist=%.1fm brg=%.0f", d, br);
    } else {
      Serial.print("  | dist=-- (need both GPS fresh)");
    }
  }
  Serial.println();
}

void checkLinks() {
  unsigned long now = millis();
  for (int id = 1; id < MAX_ID; id++) {
    PeerInfo &pr = peers[id];
    if (pr.seen && !pr.linkLost && now - pr.lastRxMs > PEER_TIMEOUT_MS) {
      pr.linkLost = true;
      Serial.printf("[LINK] No packet from vehicle %d for %.1f s - its data is UNAVAILABLE\n",
                    id, (now - pr.lastRxMs) / 1000.0);
    }
  }
}

void printStats() {
  Serial.println();
  Serial.printf("===== STATS (last %lu s)  me=%d  sent=%lu  my GPS=%s  malformed=%lu  "
                "radio re-inits=%lu (total %lu) =====\n",
                STATS_INTERVAL_MS / 1000, MY_ID, txCount,
                myGpsFresh() ? "FRESH" : (gps.location.isValid() ? "STALE" : "NOFIX"), malformed,
                radioReinits, totRadioReinits);
  radioReinits = 0;
  bool any = false;
  for (int id = 1; id < MAX_ID; id++) {
    PeerInfo &pr = peers[id];
    if (!pr.seen) continue;
    any = true;
    unsigned long expected = pr.rx + pr.lost;
    unsigned long totExpected = pr.totRx + pr.totLost;
    Serial.printf("  from %d: rx=%lu lost=%lu dup=%lu ooo=%lu stale=%lu  delivery=%.1f%%  "
                  "avgRSSI=%.0f avgSNR=%.1f  |  total rx=%lu lost=%lu delivery=%.1f%%%s\n",
                  id, pr.rx, pr.lost, pr.dup, pr.ooo, pr.stale,
                  expected ? 100.0 * pr.rx / expected : 0.0,
                  pr.rx ? (double)pr.rssiSum / pr.rx : 0.0,
                  pr.rx ? pr.snrSum / pr.rx : 0.0,
                  pr.totRx, pr.totLost,
                  totExpected ? 100.0 * pr.totRx / totExpected : 0.0,
                  pr.linkLost ? "  [LINK LOST]" : "");
    pr.rx = pr.lost = pr.dup = pr.ooo = pr.stale = 0;
    pr.rssiSum = 0; pr.snrSum = 0;
  }
  if (!any) Serial.println("  No packets received from any other vehicle yet.");
  Serial.println("=========================================================================");
  Serial.println();
  txCount = 0;
  malformed = 0;
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println();
  Serial.printf("HillGuard Stage 5 - V2V state packets.  I am VEHICLE %d\n", MY_ID);

  Serial2.setRxBufferSize(1024);
  Serial2.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);

  int attempts = 0;
  while (!initRadio()) {
    attempts++;
    Serial.printf("[ERROR] LoRa initialization failed (attempt %d). Check RA-02 wiring. Retrying...\n", attempts);
    delay(1000);
  }
  if (attempts > 0) Serial.printf("[RADIO] Started after %d failed attempt(s) - wiring is unreliable!\n", attempts);
  Serial.println("LoRa ready: 433 MHz, SF7, 125 kHz, CRC on, sync 0x48.");
  Serial.println("Packet: 30 bytes, sent every ~1.0-1.2 s.");
  Serial.println();

  randomSeed(esp_random());
  nextTxMs = millis() + 1000 + random(0, TX_JITTER_MS);
  lastStatsMs = millis();
}

void loop() {
  while (Serial2.available()) gps.encode(Serial2.read());

  int size = LoRa.parsePacket();
  if (size > 0) handlePacket(size);

  if ((long)(millis() - nextTxMs) >= 0) {
    sendState();
    nextTxMs = millis() + TX_INTERVAL_MS + random(0, TX_JITTER_MS);
  }

  checkLinks();

  // Every 2 s: make sure the radio has not silently reset
  if (millis() - lastRadioCheckMs >= 2000) {
    lastRadioCheckMs = millis();
    const char *why = nullptr;
    if (!radioHealthy(&why)) recoverRadio(why);
  }

  if (millis() - lastStatsMs >= STATS_INTERVAL_MS) {
    lastStatsMs = millis();
    printStats();
  }
}
