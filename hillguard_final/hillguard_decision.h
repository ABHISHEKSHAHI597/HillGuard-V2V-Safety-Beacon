#pragma once
#include <math.h>
#include <stdint.h>

namespace hg {

// ===================== THRESHOLDS (edit here only) =====================
constexpr float    MIN_SPEED_KMH          = 5.0f;   // both scooters must exceed this (deck: 3.0)
constexpr float    CONE_DEG               = 70.0f;  // beta of both must be below this
constexpr float    MIN_CLOSING_MS         = 1.0f;   // Vc must exceed this (deck: 0.5)
constexpr float    TCPA_MAX_S             = 6.0f;   // meeting within this many seconds
constexpr float    TCPA_RELEASE_S         = 7.0f;   // hysteresis: stay on until above this
constexpr float    DCPA_HEADON_M          = 2.0f;   // near head-on: miss distance limit
constexpr float    DCPA_CROSSING_M        = 4.0f;   // crossing paths: miss distance limit
constexpr float    DCPA_TURNING_M         = 4.0f;   // either scooter turning: limit
constexpr float    DCPA_RELEASE_MARGIN_M  = 1.0f;   // hysteresis: added to limit when already on
constexpr float    HEADON_REL_HEADING_DEG = 150.0f; // relative heading above this = near head-on
constexpr float    TURNING_YAW_DPS        = 5.0f;   // |yaw rate| above this = turning
constexpr float    HDOP_MAX               = 2.5f;
constexpr uint8_t  SATS_MIN               = 6;
constexpr uint32_t PACKET_AGE_MAX_MS      = 1500;
constexpr uint32_t GPS_AGE_MAX_MS         = 2000;
constexpr uint32_t LINK_HOLD_MS           = 1000;   // keep buzzer on this long after link loss
constexpr float    MAX_DEADRECKON_S       = 2.5f;   // cap on extrapolation of peer position
// =======================================================================

struct VehicleState {
  double   lat, lon;        // degrees
  float    speed_kmh;       // GPS speed
  float    heading_deg;     // 0..360, clockwise from north (fused gyro + GPS course)
  float    yaw_rate_dps;    // gyro Z, deg/s (sign does not matter here)
  float    hdop;
  uint8_t  sats;
  uint32_t gps_age_ms;      // age of the fix when the packet was sent
  bool     gps_valid;
};

struct PeerPacket {
  VehicleState s;
  uint32_t packet_age_ms;   // millis() - time the packet was received
  bool     crc_ok;
};

enum Reason : uint8_t {
  R_WARN = 0,        // all gates passed -> buzzer
  R_LINK_LOST,       // no fresh/valid packet
  R_BAD_GPS,         // HDOP, satellites, stale or invalid fix
  R_TOO_SLOW,        // a scooter is at or below the speed floor
  R_CONE,            // a scooter is not pointing toward the other
  R_NOT_CLOSING,     // gap not shrinking
  R_TOO_FAR,         // TCPA beyond the window
  R_PASS_SAFE        // DCPA above its limit: paths do not clash
};

inline const char* reasonText(Reason r) {
  switch (r) {
    case R_WARN:        return "BUZZER ON";
    case R_LINK_LOST:   return "silent: link lost";
    case R_BAD_GPS:     return "silent: bad GPS";
    case R_TOO_SLOW:    return "silent: too slow";
    case R_CONE:        return "silent: not pointing at each other (cone)";
    case R_NOT_CLOSING: return "silent: gap not shrinking";
    case R_TOO_FAR:     return "silent: TCPA beyond 6 s";
    case R_PASS_SAFE:   return "silent: safe pass (DCPA too large)";
  }
  return "?";
}

struct Result {
  bool   warn = false;
  Reason reason = R_LINK_LOST;
  float  R = 0;            // range, m
  float  Vc = 0;           // closing speed, m/s
  float  ttc = -1;         // s (cross-check, not a gate)
  float  tcpa = -1;        // s
  float  dcpa = -1;        // m
  float  beta_me = 0;      // deg
  float  beta_peer = 0;    // deg
  float  rel_heading = 0;  // deg
  float  dcpa_limit = 0;   // m (limit that was applied)
};

// ---------------- helpers ----------------
inline float wrap180(float a) {
  a = fmodf(a + 180.0f, 360.0f);
  if (a < 0) a += 360.0f;
  return a - 180.0f;
}
inline float absAngleDiff(float a, float b) { return fabsf(wrap180(a - b)); }

inline bool gpsOk(const VehicleState& v) {
  return v.gps_valid && v.hdop <= HDOP_MAX && v.sats >= SATS_MIN &&
         v.gps_age_ms <= GPS_AGE_MAX_MS;
}

// Peer yaw rate is not in the 30-byte packet. Estimate it from two packets.
inline float estimateYawRate(float prev_heading, float new_heading, float dt_s) {
  if (dt_s <= 0.05f) return 0;
  return wrap180(new_heading - prev_heading) / dt_s;
}

// ---------------- the six gates ----------------
// already_active = true applies the hysteresis (slightly relaxed limits).
inline Result evaluate(const VehicleState& me, const PeerPacket& pk, bool already_active) {
  Result o;
  const VehicleState& pe = pk.s;

  // GATE 1: data trustworthy
  if (!pk.crc_ok || pk.packet_age_ms > PACKET_AGE_MAX_MS) { o.reason = R_LINK_LOST; return o; }
  if (!gpsOk(me) || !gpsOk(pe))                           { o.reason = R_BAD_GPS;   return o; }

  // GATE 2: both moving
  if (me.speed_kmh <= MIN_SPEED_KMH || pe.speed_kmh <= MIN_SPEED_KMH) {
    o.reason = R_TOO_SLOW; return o;
  }

  // Relative position vector r = (dx east, dy north), metres, me = origin
  const double M_PER_DEG = 111320.0;
  const double D2R = 0.017453292519943295;
  float dx = (float)((pe.lon - me.lon) * M_PER_DEG * cos(me.lat * D2R));
  float dy = (float)((pe.lat - me.lat) * M_PER_DEG);

  // Velocity vectors (m/s), heading clockwise from north: v = speed*(sin, cos)
  float vm  = me.speed_kmh / 3.6f, vp = pe.speed_kmh / 3.6f;
  float hm  = me.heading_deg * (float)D2R, hp = pe.heading_deg * (float)D2R;
  float vmx = vm * sinf(hm), vmy = vm * cosf(hm);
  float vpx = vp * sinf(hp), vpy = vp * cosf(hp);

  // Dead reckoning: move the peer forward by the age of its data
  float age_s = (pk.packet_age_ms + pe.gps_age_ms) / 1000.0f;
  if (age_s > MAX_DEADRECKON_S) age_s = MAX_DEADRECKON_S;
  dx += vpx * age_s;
  dy += vpy * age_s;

  // Range R and line of sight bearing
  float R = sqrtf(dx * dx + dy * dy);
  if (R < 0.1f) R = 0.1f;
  float bearing = atan2f(dx, dy) / (float)D2R;          // me -> peer, clockwise from north
  o.R = R;

  // GATE 3: both pointing toward each other (relative bearing beta)
  o.beta_me   = absAngleDiff(me.heading_deg, bearing);
  o.beta_peer = absAngleDiff(pe.heading_deg, bearing + 180.0f);
  if (o.beta_me >= CONE_DEG || o.beta_peer >= CONE_DEG) { o.reason = R_CONE; return o; }

  // Relative velocity and closing speed
  float vrx = vpx - vmx, vry = vpy - vmy;
  float rv  = dx * vrx + dy * vry;                      // r . v_rel
  o.Vc = -rv / R;

  // GATE 4: gap shrinking
  if (o.Vc <= MIN_CLOSING_MS) { o.reason = R_NOT_CLOSING; return o; }
  o.ttc = R / o.Vc;                                      // cross-check only

  // TCPA
  float vv = vrx * vrx + vry * vry;                     // |v_rel|^2 (>0 because Vc>0)
  o.tcpa = -rv / vv;

  // GATE 5: meeting soon
  float tcpa_limit = already_active ? TCPA_RELEASE_S : TCPA_MAX_S;
  if (o.tcpa <= 0 || o.tcpa > tcpa_limit) { o.reason = R_TOO_FAR; return o; }

  // DCPA (miss distance)
  float cx = dx + vrx * o.tcpa, cy = dy + vry * o.tcpa;
  o.dcpa = sqrtf(cx * cx + cy * cy);

  // GATE 6: paths actually clash
  o.rel_heading = absAngleDiff(pe.heading_deg, me.heading_deg);
  bool turning = fabsf(me.yaw_rate_dps) > TURNING_YAW_DPS ||
                 fabsf(pe.yaw_rate_dps) > TURNING_YAW_DPS;
  float limit;
  if (turning)                                     limit = DCPA_TURNING_M;
  else if (o.rel_heading > HEADON_REL_HEADING_DEG) limit = DCPA_HEADON_M;
  else                                             limit = DCPA_CROSSING_M;
  if (already_active) limit += DCPA_RELEASE_MARGIN_M;
  o.dcpa_limit = limit;

  if (o.dcpa >= limit) { o.reason = R_PASS_SAFE; return o; }

  o.warn = true;
  o.reason = R_WARN;
  return o;
}

// ---------------- persistence + hysteresis + link hold ----------------
// Call update() once per evaluation tick (about every 400 ms), not on every loop().
class Decider {
 public:
  bool update(const VehicleState& me, const PeerPacket& pk, uint32_t now_ms, Result* out = nullptr) {
    Result r = evaluate(me, pk, active_);
    hist_ = ((hist_ << 1) | (r.warn ? 1 : 0)) & 0x07;           // last 3 ticks
    uint8_t cnt = (hist_ & 1) + ((hist_ >> 1) & 1) + ((hist_ >> 2) & 1);
    bool want = active_ ? (cnt >= 1) : (cnt >= 2);               // 2 of 3 to start

    if (want) {
      active_ = true;
      last_warn_ms_ = now_ms;
    } else if (active_ && r.reason == R_LINK_LOST &&
               (now_ms - last_warn_ms_) < LINK_HOLD_MS) {
      // lost packet: hold the warning for LINK_HOLD_MS
    } else {
      active_ = false;
    }
    if (out) *out = r;
    return active_;
  }
  bool active() const { return active_; }
 private:
  uint8_t  hist_ = 0;
  bool     active_ = false;
  uint32_t last_warn_ms_ = 0;
};

// Single beep pattern: 150 ms on, 183 ms off (about 3 beeps/s)
inline bool beepPhase(bool warn, uint32_t now_ms) {
  return warn && (now_ms % 333u) < 150u;
}

} // namespace hg