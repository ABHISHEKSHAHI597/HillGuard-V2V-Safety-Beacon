// =============================================================
// HillGuard V2V Safety Beacon - FINAL FIRMWARE
//
// SAME FOLDER: this file needs hillguard_decision.h next to it.
// That header holds the warning logic and ALL collision thresholds
// (edit thresholds there only).
//
// Same sketch for both prototypes. Only MY_ID changes:
//   Prototype 1 -> #define MY_ID 1   (IMU-1 calibration)
//   Prototype 2 -> #define MY_ID 2   (IMU-2 calibration)
//
// WHAT IT DOES
//   GPS   : position, speed and course (NEO-6)
//   IMU   : gyro Z gives the turn rate; heading updates at once on a bend
//   LoRa  : each board sends its state once per second and
//           receives the other board's state (433 MHz, SF7, 30-byte packet)
//   Decide: every 400 ms the decision header checks the six gates
//           (data OK, both moving, both pointing at each other, closing,
//           meeting soon, paths really clash) and decides WARN or quiet
//   Buzzer: beeps while the decision is WARN
//
// ---------------- WIRING ----------------
//   GPS  NEO-6 : VCC 3V3, GND GND, TX -> D16, RX -> D17
//   IMU  MPU   : VCC 3V3, GND GND, SDA -> D21, SCL -> D22
//   RA-02 LoRa : VCC 3V3 (never 5 V), GND GND, antenna attached
//                SCK -> D18, MISO -> D19, MOSI -> D23 (or D13, see LORA_MOSI)
//                NSS -> D5, RST -> D14, DIO0 -> D26
//   Buzzer     : GPIO 27 -> 1 kOhm -> BC547 base; collector -> buzzer (-);
//                emitter -> GND; buzzer (+) -> 5 V rail (buck OUT+ / VIN)
//   Power      : battery -> buck IN; buck OUT (5.2 V) -> VIN; common GND
//
// LIBRARIES : "LoRa" by Sandeep Mistry, "TinyGPSPlus" by Mikal Hart.
// BOARD     : NodeMCU-32S (ESP32 Dev Module). Serial Monitor 115200 baud.
//
// SERIAL COMMANDS (letter + Enter)
//   m = mute / unmute buzzer     b = 1 s test beep
//   h = heading check (turn board clockwise ~90 deg; gyro turn must go up)
//   t = stop / resume sending    g = pause / resume GPS input
//
// Thresholds are starting values. Not a proven safety system until tested.
// =============================================================

#include <SPI.h>
#include <LoRa.h>
#include <Wire.h>
#include <TinyGPSPlus.h>
#include <math.h>
#include <stdarg.h>
#include <string.h>
#include <esp_system.h>      // esp_random() seeds the TX jitter
#include "hillguard_decision.h"

// =====================================================================
//  1. SET THIS FOR EACH PROTOTYPE
// =====================================================================
#define MY_ID 1              // 1 = Prototype 1 (IMU-1), 2 = Prototype 2 (IMU-2)

// =====================================================================
//  2. PINS
// =====================================================================
#define LORA_SCK    18
#define LORA_MISO   19
// MOSI: D23 is the default. If D23 faults, move the wire to D13 and set 13.
// The stock LoRa library resets SPI to default pins, so with 13 you must
// also comment out  _spi->begin();  in LoRa.cpp (around line 124).
#define LORA_MOSI   23
#define LORA_SS      5
#define LORA_RST    14
#define LORA_DIO0   26
#define GPS_RX_PIN  16
#define GPS_TX_PIN  17
#define GPS_BAUD    9600
#define I2C_SDA     21
#define I2C_SCL     22
#define BUZZER_PIN  27

// =====================================================================
//  3. HYPER-PARAMETERS (timing, heading, IMU).
//     Collision thresholds are in hillguard_decision.h (namespace hg).
// =====================================================================

// ---- radio and timing ----
const unsigned long LORA_FREQ_HZ      = 433E6;   // 433 MHz band
const uint8_t       LORA_SYNC_WORD    = 0x48;    // must match on both boards
const unsigned long TX_INTERVAL_MS    = 1000;     // base time between my packets
// Each packet is ~72 ms on air, so two boards collide roughly 1 in 4 times.
// If the TX/RX lines show many losses, raise this value.
const unsigned long TX_JITTER_MS      = 200;     // random 0-200 ms extra, so boards drift apart
const unsigned long PEER_TIMEOUT_MS   = 2500;    // no packet this long = link down
const unsigned long GPS_STALE_MS      = 2000;    // GPS fix older than this = stale
const unsigned long DECIDE_PERIOD_MS  = 400;     // decision tick. Keep at 400: the decision
                                                 // header counts 3 ticks of 400 ms.

// ---- speed and heading ----
const double STOPPED_SPEED_MPS  = 3.0 / 3.6;     // below 3 km/h = stopped (heading not trusted)
const double GPS_ANCHOR_KMPH    = 5.0;           // GPS course used only above this speed
const double GPS_PULL_GAIN      = 0.3;           // on each GPS fix, pull gyro heading 30% toward GPS
const double GPS_PULL_MAX_DEG   = 45.0;          // larger disagreement = take GPS course fully
const unsigned long HEADING_GYRO_ONLY_MS = 10000; // gyro heading trusted this long without a new GPS course

// ---- IMU ----
const unsigned long IMU_PERIOD_MS = 10;          // gyro read every 10 ms (100 Hz)
const int    GYRO_Z_SIGN  = -1;                  // -1 or +1. Check with the 'h' command.
const double ACC_MAG_LOW  = 0.90;                // accel |a| outside this range = warning
const double ACC_MAG_HIGH = 1.10;

// =====================================================================
//  4. IMU CALIBRATION (Stage 4). IMU-1 -> Prototype 1, IMU-2 -> Prototype 2
// =====================================================================
#if MY_ID == 1
const float ACC_OFF[3]   = {+0.0388f, -0.0040f, +0.0282f};
const float ACC_SCALE[3] = {0.9955f, 0.9990f, 1.0024f};
#else
const float ACC_OFF[3]   = {-0.0151f, +0.0005f, +0.0411f};
const float ACC_SCALE[3] = {0.9924f, 0.9874f, 1.0143f};
#endif

// =====================================================================
//  5. PACKET (30 bytes, same layout on both boards)
// =====================================================================
const uint8_t PKT_MAGIC   = 0xA7;
const uint8_t PKT_VERSION = 7;
const uint8_t F_GPS_VALID = 0x01, F_GPS_FRESH = 0x02, F_HEADING_VALID = 0x04,
              F_IMU_OK = 0x10;

struct __attribute__((packed)) StatePacket {
  uint8_t  magic, version, vehicleId, flags;
  uint16_t seq;
  uint32_t utcMsOfDay;
  int32_t  latE7, lonE7;
  uint16_t speedCms;
  uint16_t headingCdeg;   // fused heading, 0.01 deg
  uint8_t  sats, hdopX10;
  uint16_t fixAgeMs;
  uint8_t  heardId;       // peer I heard most recently (0 = none)
  uint8_t  heardAgeDs;    // its age in 0.1 s (255 = none)
  uint16_t crc;           // CRC-16 of the bytes above
};
static_assert(sizeof(StatePacket) == 30, "StatePacket must be 30 bytes");

// =====================================================================
//  6. STATE
// =====================================================================
struct Peer {
  bool seen = false;
  uint16_t lastSeq = 0;
  unsigned long lastRxMs = 0;
  StatePacket last;
  int   rssi = 0;
  float snr = 0;
  float yawDps = 0;                 // peer turn rate, estimated from its heading change
  unsigned long gotSec = 0, lostSec = 0, dupSec = 0, oooSec = 0;
  bool restartSec = false;
};
const int MAX_ID = 4;
Peer peers[MAX_ID];
hg::Decider deciders[MAX_ID];       // one decision per peer (from hillguard_decision.h)
hg::Result  lastRes[MAX_ID];        // last decision details, for the report
bool warnActive = false;            // true while any peer is in WARN

TinyGPSPlus gps;
bool gpsPaused = false, txMuted = false, buzzerMuted = false;
uint16_t mySeq = 0;
unsigned long nextTxMs = 0, lastReportMs = 0, lastDecideMs = 0, lastRadioCheckMs = 0;
unsigned long lastImuMs = 0, testBeepUntil = 0, headingCheckUntil = 0, lastHcMs = 0;
unsigned long lastAirMs = 0;
bool lastSendOk = true, radioOk = true;
unsigned long malSec = 0;
char malLast[48] = "";

// heading
bool   headingAnchored = false;
double fusedHeading = 0;            // degrees 0..360, 0 = North
unsigned long anchorMs = 0;

// IMU
bool  imuOk = false;
const uint8_t MPU_ADDR = 0x68;
float gyroBiasZ = 0, gyroZ = 0, accMag = 0;
double gyroTurnTotal = 0;
unsigned long imuErrors = 0, imuErrorsAtReport = 0, imuResets = 0;
unsigned long lastImuUs = 0, imuCfgCheckMs = 0, stillSinceMs = 0;

// =====================================================================
//  7. HELPERS
// =====================================================================
double wrap360(double h) { h = fmod(h, 360.0); return h < 0 ? h + 360.0 : h; }

uint16_t crc16(const uint8_t *data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= (uint16_t)data[i] << 8;
    for (int b = 0; b < 8; b++) crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : (crc << 1);
  }
  return crc;
}

bool myGpsFresh() { return gps.location.isValid() && gps.location.age() <= GPS_STALE_MS; }
bool peerAlive(const Peer &p, unsigned long now) { return p.seen && (now - p.lastRxMs) <= PEER_TIMEOUT_MS; }
bool peerHearsMe(const Peer &p) {
  return p.last.heardId == MY_ID && p.last.heardAgeDs != 255 &&
         (unsigned long)p.last.heardAgeDs * 100UL <= PEER_TIMEOUT_MS;
}

void addProb(char *buf, size_t cap, const char *fmt, ...) {
  size_t len = strlen(buf);
  if (len > 0 && len < cap - 3) { snprintf(buf + len, cap - len, "; "); len = strlen(buf); }
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf + len, cap - len, fmt, ap);
  va_end(ap);
}

// =====================================================================
//  8. IMU: gyro for heading, accelerometer for health
// =====================================================================
bool imuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}
bool imuRead(uint8_t reg, uint8_t *buf, int n) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADDR, n) != n) return false;
  for (int i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}
bool imuConfigure() {
  bool ok = imuWrite(0x6B, 0x01);   // wake up
  delay(10);
  ok &= imuWrite(0x19, 9);          // sample rate 100 Hz
  ok &= imuWrite(0x1A, 0x03);       // low-pass ~44 Hz
  ok &= imuWrite(0x1B, 0x08);       // gyro +-500 deg/s
  ok &= imuWrite(0x1C, 0x08);       // accel +-4 g
  return ok;
}
bool imuInit() {
  uint8_t who = 0;
  if (!imuRead(0x75, &who, 1)) return false;
  if (who != 0x68 && who != 0x70 && who != 0x71 && who != 0x98) return false;
  return imuConfigure();
}
void imuCalibrateGyro() {
  Serial.println("Gyro calibration: keep the board STILL for 3 s...");
  double sum = 0; int n = 0;
  unsigned long t0 = millis();
  while (millis() - t0 < 3000) {
    uint8_t b[2];
    if (imuRead(0x47, b, 2)) { sum += (int16_t)((b[0] << 8) | b[1]) / 65.5; n++; }
    delay(5);
  }
  if (n > 50) gyroBiasZ = sum / n;
  Serial.printf("Gyro Z bias = %.3f deg/s (%d samples)\n", gyroBiasZ, n);
}

void updateImu() {
  unsigned long nowUs = micros();
  double dt = lastImuUs ? (nowUs - lastImuUs) / 1e6 : 0;
  lastImuUs = nowUs;
  if (!imuOk) return;

  uint8_t a[6];
  if (!imuRead(0x3B, a, 6)) { imuErrors++; return; }
  double ax = (int16_t)((a[0] << 8) | a[1]) / 8192.0;
  double ay = (int16_t)((a[2] << 8) | a[3]) / 8192.0;
  double az = (int16_t)((a[4] << 8) | a[5]) / 8192.0;
  ax = (ax - ACC_OFF[0]) / ACC_SCALE[0];
  ay = (ay - ACC_OFF[1]) / ACC_SCALE[1];
  az = (az - ACC_OFF[2]) / ACC_SCALE[2];
  accMag = sqrt(ax * ax + ay * ay + az * az);

  uint8_t g[2];
  if (!imuRead(0x47, g, 2)) { imuErrors++; return; }
  double rawZ = (int16_t)((g[0] << 8) | g[1]) / 65.5;
  double rate = GYRO_Z_SIGN * (rawZ - gyroBiasZ);   // deg/s, clockwise positive
  gyroZ = rate;

  // Integrate the turn since the last read: this gives instant heading on bends
  if (dt > 0 && dt < 0.2) {
    gyroTurnTotal += rate * dt;
    if (headingAnchored) fusedHeading = wrap360(fusedHeading + rate * dt);
  }

  // Re-learn the gyro zero slowly while standing still
  bool stopped = gps.speed.isValid() && gps.speed.mps() < STOPPED_SPEED_MPS && myGpsFresh();
  if (stopped) {
    if (stillSinceMs == 0) stillSinceMs = millis();
    if (millis() - stillSinceMs > 2000 && fabs(rawZ - gyroBiasZ) < 3.0)
      gyroBiasZ = 0.998 * gyroBiasZ + 0.002 * rawZ;
  } else {
    stillSinceMs = 0;
  }

  // Once a second: has the IMU lost its settings (power glitch)?
  if (millis() - imuCfgCheckMs >= 1000) {
    imuCfgCheckMs = millis();
    uint8_t cfg = 0;
    if (!imuRead(0x1C, &cfg, 1) || cfg != 0x08) { imuResets++; imuConfigure(); }
  }
}

// =====================================================================
//  9. HEADING: GPS course corrects the gyro heading on each fix
// =====================================================================
void anchorHeadingFromGps() {
  if (!(gps.course.isValid() && gps.speed.isValid() && gps.speed.kmph() >= GPS_ANCHOR_KMPH)) return;
  // GPS course describes the motion at the fix; move it to "now" with the gyro
  double h = gps.course.deg();
  if (imuOk) h += gyroZ * (gps.course.age() / 1000.0);
  h = wrap360(h);
  double sd = fmod(h - fusedHeading + 540.0, 360.0) - 180.0;   // signed difference, -180..180
  if (!headingAnchored || !imuOk || fabs(sd) > GPS_PULL_MAX_DEG) fusedHeading = h;
  else fusedHeading = wrap360(fusedHeading + GPS_PULL_GAIN * sd);
  headingAnchored = true;
  anchorMs = millis();
}

bool myHeadingValid() {
  if (!headingAnchored) return false;
  if (!gps.speed.isValid() || gps.speed.mps() < STOPPED_SPEED_MPS) return false;
  unsigned long maxAge = imuOk ? HEADING_GYRO_ONLY_MS : 2000;
  return millis() - anchorMs <= maxAge;
}

// =====================================================================
//  10. RADIO
// =====================================================================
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
  if (!LoRa.begin(LORA_FREQ_HZ)) return false;
  LoRa.setSyncWord(LORA_SYNC_WORD);
  LoRa.enableCrc();
  LoRa.receive();
  return true;
}
bool radioHealthy(const char **why) {
  if (radioReadReg(0x42) != 0x12) { *why = "not responding on SPI"; return false; }
  if (!(radioReadReg(0x01) & 0x80)) { *why = "left LoRa mode (reset)"; return false; }
  if (radioReadReg(0x39) != LORA_SYNC_WORD) { *why = "sync word changed (reset)"; return false; }
  return true;
}
void recoverRadio(const char *why) {
  Serial.printf("[RADIO] %s - re-initialising\n", why);
  for (int i = 1; i <= 5; i++) {
    if (initRadio()) { Serial.printf("[RADIO] recovered on attempt %d\n", i); radioOk = true; return; }
    delay(200);
  }
  radioOk = false;
  Serial.println("[RADIO] recovery FAILED - check RA-02 wiring");
}

void sendState() {
  StatePacket p;
  memset(&p, 0, sizeof(p));
  p.magic = PKT_MAGIC;
  p.version = PKT_VERSION;
  p.vehicleId = MY_ID;
  p.seq = mySeq++;

  bool valid = gps.location.isValid();
  unsigned long age = valid ? gps.location.age() : 0xFFFFFFFFUL;
  if (valid) p.flags |= F_GPS_VALID;
  if (valid && age <= GPS_STALE_MS) p.flags |= F_GPS_FRESH;
  if (imuOk) p.flags |= F_IMU_OK;
  if (valid) {
    p.latE7 = (int32_t)llround(gps.location.lat() * 1e7);
    p.lonE7 = (int32_t)llround(gps.location.lng() * 1e7);
  }
  if (gps.speed.isValid()) p.speedCms = (uint16_t)constrain(lround(gps.speed.mps() * 100.0), 0L, 65535L);
  if (myHeadingValid()) {
    p.flags |= F_HEADING_VALID;
    p.headingCdeg = (uint16_t)(lround(fusedHeading * 100.0) % 36000);
  }
  p.sats = gps.satellites.isValid() ? (uint8_t)min((uint32_t)255, gps.satellites.value()) : 0;
  p.hdopX10 = gps.hdop.isValid() ? (uint8_t)min(255L, lround(gps.hdop.hdop() * 10.0)) : 255;
  p.fixAgeMs = valid ? (uint16_t)min(65535UL, age) : 65535;
  if (gps.time.isValid())
    p.utcMsOfDay = ((uint32_t)gps.time.hour() * 3600UL + gps.time.minute() * 60UL + gps.time.second()) * 1000UL
                   + gps.time.centisecond() * 10UL;

  unsigned long now = millis(), bestAge = 0xFFFFFFFFUL;
  int bestId = 0;
  for (int id = 1; id < MAX_ID; id++) {
    if (!peerAlive(peers[id], now)) continue;
    unsigned long a = now - peers[id].lastRxMs;
    if (a < bestAge) { bestAge = a; bestId = id; }
  }
  p.heardId = bestId;
  p.heardAgeDs = bestId ? (uint8_t)min(254UL, bestAge / 100) : 255;
  p.crc = crc16((uint8_t *)&p, sizeof(p) - 2);

  unsigned long t0 = micros();
  LoRa.beginPacket();
  LoRa.write((uint8_t *)&p, sizeof(p));
  int ok = LoRa.endPacket();        // blocks ~72 ms until sent
  lastAirMs = (micros() - t0) / 1000;
  lastSendOk = (ok == 1);
  LoRa.receive();
}

void handleRx(int size) {
  uint8_t buf[64];
  int n = 0;
  int rssi = LoRa.packetRssi();
  float snr = LoRa.packetSnr();
  while (LoRa.available()) {
    int c = LoRa.read();
    if (n < 64) buf[n++] = (uint8_t)c;
  }
  if (size != (int)sizeof(StatePacket)) {
    malSec++; snprintf(malLast, sizeof(malLast), "wrong size %d", size); return;
  }
  StatePacket p;
  memcpy(&p, buf, sizeof(p));
  if (p.magic != PKT_MAGIC || p.version != PKT_VERSION) {
    malSec++; snprintf(malLast, sizeof(malLast), "wrong marker/version"); return;
  }
  if (crc16(buf, sizeof(p) - 2) != p.crc) {
    malSec++; snprintf(malLast, sizeof(malLast), "CRC mismatch"); return;
  }
  if (p.vehicleId == MY_ID || p.vehicleId == 0 || p.vehicleId >= MAX_ID) {
    malSec++; snprintf(malLast, sizeof(malLast), "bad id %u", p.vehicleId); return;
  }

  Peer &pr = peers[p.vehicleId];
  unsigned long now = millis();
  if (pr.seen) {
    uint16_t diff = (uint16_t)(p.seq - pr.lastSeq);
    bool restarted = (now - pr.lastRxMs > PEER_TIMEOUT_MS) && diff >= 32768;
    if (diff == 0)                   { pr.dupSec++; return; }
    if (diff >= 32768 && !restarted) { pr.oooSec++; return; }
    if (restarted)                   pr.restartSec = true;
    else if (diff > 1)               pr.lostSec += diff - 1;
  }

  // Peer turn rate: the packet has no gyro field, so estimate it from the heading change
  if (pr.seen && (p.flags & F_HEADING_VALID) && (pr.last.flags & F_HEADING_VALID) &&
      (now - pr.lastRxMs) <= PEER_TIMEOUT_MS) {
    float dt = (now - pr.lastRxMs) / 1000.0f;
    pr.yawDps = hg::estimateYawRate(pr.last.headingCdeg / 100.0f, p.headingCdeg / 100.0f, dt);
  } else {
    pr.yawDps = 0;
  }

  pr.seen = true;
  pr.lastSeq = p.seq;
  pr.lastRxMs = now;
  pr.last = p;
  pr.rssi = rssi;
  pr.snr = snr;
  pr.gotSec++;
}

// =====================================================================
//  11. DECISION (uses hillguard_decision.h)
// =====================================================================
// My state, from my own GPS and IMU
hg::VehicleState buildMyState() {
  hg::VehicleState s{};
  s.lat = gps.location.isValid() ? gps.location.lat() : 0.0;
  s.lon = gps.location.isValid() ? gps.location.lng() : 0.0;
  s.speed_kmh = gps.speed.isValid() ? (float)gps.speed.kmph() : 0.0f;
  s.heading_deg = myHeadingValid() ? (float)fusedHeading : 0.0f;
  s.yaw_rate_dps = gyroZ;
  s.hdop = gps.hdop.isValid() ? (float)gps.hdop.hdop() : 99.0f;
  s.sats = gps.satellites.isValid() ? (uint8_t)min((uint32_t)255, gps.satellites.value()) : 0;
  s.gps_age_ms = gps.location.isValid() ? (uint32_t)gps.location.age() : 0xFFFFFFFFu;
  // Heading must be known before the cone test. Below the speed floor it does not matter.
  s.gps_valid = gps.location.isValid() && (myHeadingValid() || s.speed_kmh <= hg::MIN_SPEED_KMH);
  return s;
}

// A peer's state, from its last packet
hg::PeerPacket buildPeerPacket(const Peer &pr, unsigned long now) {
  hg::PeerPacket pk{};
  const StatePacket &p = pr.last;
  pk.s.lat = p.latE7 / 1e7;
  pk.s.lon = p.lonE7 / 1e7;
  pk.s.speed_kmh = p.speedCms / 100.0f * 3.6f;
  pk.s.heading_deg = p.headingCdeg / 100.0f;
  pk.s.yaw_rate_dps = pr.yawDps;
  pk.s.hdop = (p.hdopX10 == 255) ? 99.0f : p.hdopX10 / 10.0f;
  pk.s.sats = p.sats;
  pk.s.gps_age_ms = p.fixAgeMs;
  bool hdgOk = (p.flags & F_HEADING_VALID) || pk.s.speed_kmh <= hg::MIN_SPEED_KMH;
  pk.s.gps_valid = (p.flags & F_GPS_VALID) && (p.flags & F_GPS_FRESH) && hdgOk;
  pk.packet_age_ms = (uint32_t)(now - pr.lastRxMs);
  pk.crc_ok = true;                 // only CRC-checked packets are stored
  return pk;
}

void decideAll() {
  unsigned long now = millis();
  hg::VehicleState me = buildMyState();
  warnActive = false;
  for (int id = 1; id < MAX_ID; id++) {
    if (id == MY_ID) continue;
    Peer &pr = peers[id];
    hg::PeerPacket pk{};
    if (pr.seen) {
      pk = buildPeerPacket(pr, now);
    } else {
      pk.crc_ok = false;                  // nothing received yet
      pk.packet_age_ms = 0xFFFFFFFFu;
    }
    bool was = deciders[id].active();
    bool on = deciders[id].update(me, pk, (uint32_t)now, &lastRes[id]);
    if (on != was) {
      Serial.printf("[DECISION] peer %d: %s -> %s  (%s)\n", id, was ? "WARN" : "quiet",
                    on ? "WARN" : "quiet", hg::reasonText(lastRes[id].reason));
    }
    if (on) warnActive = true;
  }
}

// =====================================================================
//  12. BUZZER
// =====================================================================
void updateBuzzer() {
  unsigned long now = millis();
  bool beep = false;
  if ((long)(testBeepUntil - now) > 0)             beep = true;
  else if (!buzzerMuted && warnActive)             beep = hg::beepPhase(true, (uint32_t)now);
  digitalWrite(BUZZER_PIN, beep ? HIGH : LOW);
}

// =====================================================================
//  13. SERIAL REPORT (one block per second)
// =====================================================================
void printReport() {
  unsigned long now = millis();
  lastReportMs = now;

  bool gFresh = myGpsFresh();
  bool gValid = gps.location.isValid();
  unsigned sats = gps.satellites.isValid() ? gps.satellites.value() : 0;
  double hdop = gps.hdop.isValid() ? gps.hdop.hdop() : -1.0;

  char tp[200] = "";
  if (!gValid) addProb(tp, sizeof(tp), "GPS no fix");
  else if (!gFresh) addProb(tp, sizeof(tp), "GPS stale");
  if (gValid && sats < hg::SATS_MIN) addProb(tp, sizeof(tp), "only %u satellites", sats);
  if (hdop < 0) addProb(tp, sizeof(tp), "HDOP unknown");
  else if (hdop > hg::HDOP_MAX) addProb(tp, sizeof(tp), "HDOP %.1f", hdop);
  if (gps.speed.isValid() && gps.speed.kmph() > hg::MIN_SPEED_KMH && !myHeadingValid())
    addProb(tp, sizeof(tp), "heading not known yet");
  if (!imuOk) addProb(tp, sizeof(tp), "IMU missing");
  else {
    if (accMag < ACC_MAG_LOW || accMag > ACC_MAG_HIGH) addProb(tp, sizeof(tp), "accel |a|=%.2f", accMag);
    if (imuErrors > imuErrorsAtReport) addProb(tp, sizeof(tp), "IMU read errors %lu", imuErrors - imuErrorsAtReport);
  }
  if (!lastSendOk) addProb(tp, sizeof(tp), "send failed");
  if (lastAirMs < 40 || lastAirMs > 300) addProb(tp, sizeof(tp), "airtime %lu ms abnormal", lastAirMs);
  if (!radioOk) addProb(tp, sizeof(tp), "radio not working");
  if (txMuted) addProb(tp, sizeof(tp), "sending STOPPED (t)");
  if (gpsPaused) addProb(tp, sizeof(tp), "GPS input PAUSED (g)");

  Serial.printf("\n==== t=%lus  ME id=%d  BUZZER=%s ====\n", now / 1000, MY_ID, warnActive ? "ON" : "off");
  Serial.printf("ME   GPS=%s sats=%u hdop=%.1f spd=%.1fkm/h hdg=",
                gValid ? (gFresh ? "FRESH" : "STALE") : "NOFIX", sats, hdop,
                gps.speed.isValid() ? gps.speed.kmph() : 0.0);
  if (myHeadingValid()) Serial.printf("%.0f", fusedHeading); else Serial.print("--");
  Serial.printf("  IMU=%s |a|=%.2f gyro=%+.1f deg/s  => %s%s\n",
                imuOk ? "OK" : "MISSING", accMag, gyroZ, tp[0] ? "PROBLEM: " : "OK", tp);
  Serial.printf("TX   seq=%u air=%lums send=%s\n", (unsigned)(mySeq ? mySeq - 1 : 0), lastAirMs, lastSendOk ? "OK" : "FAIL");
  if (malSec > 0) Serial.printf("RX   malformed this second: %lu (last: %s)\n", malSec, malLast);

  bool anyLink = false, anyAlive = false;
  for (int id = 1; id < MAX_ID; id++) {
    if (id == MY_ID) continue;
    Peer &pr = peers[id];
    if (!pr.seen) { Serial.printf("RX   id=%d: nothing received yet\n", id); continue; }
    anyLink = true;
    bool alive = peerAlive(pr, now);
    if (alive) anyAlive = true;
    bool hears = peerHearsMe(pr);
    char rp[240] = "";
    if (!alive) addProb(rp, sizeof(rp), "silent for %lu s", (now - pr.lastRxMs) / 1000);
    if (pr.lostSec) addProb(rp, sizeof(rp), "lost %lu packet(s)", pr.lostSec);
    if (pr.dupSec) addProb(rp, sizeof(rp), "duplicates %lu", pr.dupSec);
    if (pr.oooSec) addProb(rp, sizeof(rp), "out-of-order %lu", pr.oooSec);
    if (pr.restartSec) addProb(rp, sizeof(rp), "peer restarted");
    if (!hears) addProb(rp, sizeof(rp), "peer does NOT hear me");
    if (!(pr.last.flags & F_GPS_VALID)) addProb(rp, sizeof(rp), "peer GPS no fix");
    else if (!(pr.last.flags & F_GPS_FRESH)) addProb(rp, sizeof(rp), "peer GPS stale");
    if (!(pr.last.flags & F_IMU_OK)) addProb(rp, sizeof(rp), "peer IMU missing");
    if (pr.rssi < -115 && alive) addProb(rp, sizeof(rp), "weak signal %d dBm", pr.rssi);

    Serial.printf("RX   id=%d rssi=%d snr=%.1f got=%lu lost=%lu link=%s hearsMe=%s => %s%s\n",
                  id, pr.rssi, pr.snr, pr.gotSec, pr.lostSec, alive ? "UP" : "DOWN",
                  hears ? "YES" : "NO", rp[0] ? "PROBLEM: " : "OK", rp);
    const hg::Result &r = lastRes[id];
    Serial.printf("     R=%.1fm Vc=%.1fm/s TCPA=%.1fs DCPA=%.1fm (limit %.1f) beta_me=%.0f beta_peer=%.0f relHdg=%.0f\n",
                  r.R, r.Vc, r.tcpa, r.dcpa, r.dcpa_limit, r.beta_me, r.beta_peer, r.rel_heading);
    Serial.printf("     DECISION: %s  => peer %s\n", hg::reasonText(r.reason),
                  deciders[id].active() ? "WARN" : "quiet");

    pr.gotSec = pr.lostSec = pr.dupSec = pr.oooSec = 0;
    pr.restartSec = false;
  }
  if (!anyLink) Serial.println("RX   no peers seen yet");

  Serial.printf("LINK %s   buzzer=%s\n", anyAlive ? "UP" : "DOWN",
                buzzerMuted ? "MUTED" : (warnActive ? "ON" : "off"));

  malSec = 0;
  malLast[0] = 0;
  imuErrorsAtReport = imuErrors;
}

// =====================================================================
//  14. COMMANDS
// =====================================================================
void handleCommands() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 't' || c == 'T') { txMuted = !txMuted; Serial.printf(">> sending %s\n", txMuted ? "STOPPED" : "RESUMED"); }
    else if (c == 'g' || c == 'G') { gpsPaused = !gpsPaused; Serial.printf(">> GPS input %s\n", gpsPaused ? "PAUSED" : "RESUMED"); }
    else if (c == 'm' || c == 'M') { buzzerMuted = !buzzerMuted; Serial.printf(">> buzzer %s\n", buzzerMuted ? "MUTED" : "UNMUTED"); }
    else if (c == 'b' || c == 'B') { testBeepUntil = millis() + 1000; Serial.println(">> test beep (1 s)"); }
    else if (c == 'h' || c == 'H') {
      gyroTurnTotal = 0;
      headingCheckUntil = millis() + 15000;
      Serial.println(">> heading check 15 s: turn the board CLOCKWISE (seen from above) by ~90 deg.");
      Serial.println("   'gyro turn' should go UP to about +90. If it goes to -90, set GYRO_Z_SIGN to +1.");
    }
  }
}

// =====================================================================
//  15. SETUP AND LOOP
// =====================================================================
void setup() {
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  pinMode(LORA_SS, OUTPUT);
  digitalWrite(LORA_SS, HIGH);

  Serial.begin(115200);
  delay(500);
  Serial.println();
  Serial.printf("HillGuard V2V final firmware.  I am VEHICLE %d\n", MY_ID);

  Serial2.setRxBufferSize(1024);
  Serial2.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);
  imuOk = imuInit();
  if (imuOk) { Serial.printf("IMU OK (IMU-%d calibration)\n", MY_ID); imuCalibrateGyro(); }
  else       Serial.println("[WARN] IMU missing - heading from GPS only");

  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_SS);
  int attempts = 0;
  while (!initRadio()) {
    attempts++;
    Serial.printf("[ERROR] LoRa init failed (attempt %d) - check RA-02 wiring\n", attempts);
    delay(1000);
  }
  Serial.println("LoRa OK: 433 MHz, SF7, BW125, CRC on, sync 0x48");
  Serial.printf("Packet %d bytes, TX every %lu-%lu ms, decision every %lu ms.\n",
                (int)sizeof(StatePacket), TX_INTERVAL_MS, TX_INTERVAL_MS + TX_JITTER_MS, DECIDE_PERIOD_MS);
  Serial.println("Buzzer sounds while both vehicles approach each other (rules in hillguard_decision.h).");
  Serial.println("Commands: m mute | b beep | h heading | t stop TX | g pause GPS");
  Serial.println("Thresholds are starting values - NOT a proven safety system until tested.");
  Serial.println();

  randomSeed(esp_random());
  nextTxMs = millis() + 500 + random(0, TX_JITTER_MS);
  lastReportMs = lastDecideMs = lastRadioCheckMs = lastImuMs = millis();
}

void loop() {
  handleCommands();

  while (Serial2.available()) {
    char c = Serial2.read();
    if (!gpsPaused && gps.encode(c) && gps.course.isUpdated()) anchorHeadingFromGps();
  }

  unsigned long now = millis();
  if (now - lastImuMs >= IMU_PERIOD_MS) { lastImuMs = now; updateImu(); }

  int size = LoRa.parsePacket();
  if (size > 0) handleRx(size);

  now = millis();
  if ((long)(now - nextTxMs) >= 0) {
    if (!txMuted) sendState();
    nextTxMs = millis() + TX_INTERVAL_MS + random(0, TX_JITTER_MS);
  }

  if (now - lastDecideMs >= DECIDE_PERIOD_MS) { lastDecideMs = now; decideAll(); }

  if (now - lastRadioCheckMs >= 2000) {
    lastRadioCheckMs = now;
    const char *why = nullptr;
    if (!radioHealthy(&why)) recoverRadio(why);
    else radioOk = true;
  }

  if ((long)(headingCheckUntil - now) > 0 && now - lastHcMs >= 250) {
    lastHcMs = now;
    Serial.printf("   gyro turn = %+.0f deg   (rate %.1f deg/s)\n", gyroTurnTotal, gyroZ);
  }

  updateBuzzer();

  if (now - lastReportMs >= 1000) printReport();
}
