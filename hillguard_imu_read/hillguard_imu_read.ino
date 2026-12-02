// =============================================================
// HillGuard V2V Safety Beacon - Stage 4, Test B (v2)
// IMU readings with per-module accelerometer calibration and a
// built-in 5-minute drift test that prints its own summary.
//
// Wiring: VCC -> 3V3, GND -> GND, SCL -> GPIO22, SDA -> GPIO21
// No external library. Serial Monitor: 115200 baud, "New Line".
//
// Commands (type the letter and press Enter):
//   r  -> reset yaw to 0
//   c  -> recalibrate the gyro (keep the sensor still for 6 s)
//   d  -> 5-minute drift test: calibrates the gyro, then measures for
//         300 s without printing every line, then prints a SUMMARY
//
// Output line units:
//   ax ay az amag -> g (accelerometer, calibration applied if filled in)
//   gx gy gz      -> deg/s (gyro bias removed)
//   pitch roll    -> degrees from the accelerometer (valid only when not accelerating)
//   yaw           -> degrees, integrated gyro Z (drifts over time)
//   temp          -> chip temperature, degC
//   err           -> failed I2C reads,  rst -> times the chip lost power/settings
// =============================================================

#include <Wire.h>
#include <math.h>

// ================= SELECT THE CONNECTED MODULE =================
#define IMU_ID 2      // 1 = module labelled IMU-1, 2 = module labelled IMU-2

// Paste the values printed by hillguard_imu_calibrate.ino here.
// {0,0,0} and {1,1,1} mean "not calibrated yet".
const float ACC_OFF_IMU1[3]   = {+0.0388, -0.0040, +0.0282};
const float ACC_SCALE_IMU1[3] = {0.9955, 0.9990, 1.0024};
const float ACC_OFF_IMU2[3]   = {-0.0151, +0.0005, +0.0411};
const float ACC_SCALE_IMU2[3] = {0.9924, 0.9874, 1.0143};
// ===============================================================

#define I2C_SDA 21
#define I2C_SCL 22

const uint8_t REG_SMPLRT_DIV    = 0x19;
const uint8_t REG_CONFIG        = 0x1A;
const uint8_t REG_GYRO_CONFIG   = 0x1B;
const uint8_t REG_ACCEL_CONFIG  = 0x1C;
const uint8_t REG_ACCEL_CONFIG2 = 0x1D;
const uint8_t REG_ACCEL_XOUT_H  = 0x3B;
const uint8_t REG_PWR_MGMT_1    = 0x6B;
const uint8_t REG_WHO_AM_I      = 0x75;

const float ACC_COUNTS_PER_G    = 8192.0;   // +/-4 g
const float GYRO_COUNTS_PER_DPS = 65.5;     // +/-500 deg/s

const unsigned long SAMPLE_US     = 10000;  // 100 Hz
const unsigned long PRINT_MS      = 200;
const int           CAL_SAMPLES   = 500;
const unsigned long DRIFT_TEST_MS = 300000; // 5 minutes

// Pass criteria used in the drift summary
const float PASS_MAX_DRIFT_DPM  = 3.0;      // yaw drift, deg per minute
const float PASS_MAX_GZ_STD     = 0.20;     // gyro Z noise, deg/s
const float PASS_MAX_AMAG_ERR   = 0.02;     // | |a| - 1 g |

uint8_t mpuAddr = 0x68;
uint8_t chipId  = 0;
const float *accOff;
const float *accScale;
bool accCalibrated = false;

float gyroBias[3] = {0, 0, 0};
float yawDeg = 0;
float ax, ay, az, gx, gy, gz, tempC;

unsigned long lastSampleUs = 0, lastPrintMs = 0, lastCheckMs = 0;
unsigned long errCount = 0, resetCount = 0;
int consecutiveErr = 0;

// ---- drift test state ----
bool driftActive = false;
unsigned long driftStartMs = 0, driftLastReportMs = 0, driftN = 0;
double dSum[7], dSum2[7];          // ax ay az amag gx gy gz
float driftTempStart = 0, driftYawMin = 0, driftYawMax = 0;
unsigned long driftErrStart = 0, driftRstStart = 0;

// ---------- I2C helpers ----------
bool writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(mpuAddr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool readRegs(uint8_t reg, uint8_t *buf, int n) {
  Wire.beginTransmission(mpuAddr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)mpuAddr, n) != n) return false;
  for (int i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

int16_t toInt16(uint8_t hi, uint8_t lo) { return (int16_t)((hi << 8) | lo); }

// Raw read: accel in g (NOT calibrated), gyro in deg/s (bias NOT removed)
bool readRaw(float a[3], float g[3], float &t) {
  uint8_t b[14];
  if (!readRegs(REG_ACCEL_XOUT_H, b, 14)) return false;
  a[0] = toInt16(b[0], b[1]) / ACC_COUNTS_PER_G;
  a[1] = toInt16(b[2], b[3]) / ACC_COUNTS_PER_G;
  a[2] = toInt16(b[4], b[5]) / ACC_COUNTS_PER_G;
  int16_t rawT = toInt16(b[6], b[7]);
  t = (chipId == 0x68) ? rawT / 340.0 + 36.53 : rawT / 333.87 + 21.0;
  g[0] = toInt16(b[8],  b[9])  / GYRO_COUNTS_PER_DPS;
  g[1] = toInt16(b[10], b[11]) / GYRO_COUNTS_PER_DPS;
  g[2] = toInt16(b[12], b[13]) / GYRO_COUNTS_PER_DPS;
  return true;
}

bool findMpu() {
  const uint8_t cand[2] = {0x68, 0x69};
  for (int i = 0; i < 2; i++) {
    Wire.beginTransmission(cand[i]);
    if (Wire.endTransmission() == 0) { mpuAddr = cand[i]; return true; }
  }
  return false;
}

bool configureMpu() {
  if (!writeReg(REG_PWR_MGMT_1, 0x80)) return false;
  delay(100);
  if (!writeReg(REG_PWR_MGMT_1, 0x01)) return false;
  delay(100);
  if (!writeReg(REG_CONFIG,       0x03)) return false;
  if (!writeReg(REG_SMPLRT_DIV,   0x09)) return false;
  if (!writeReg(REG_GYRO_CONFIG,  0x08)) return false;
  if (!writeReg(REG_ACCEL_CONFIG, 0x08)) return false;
  if (chipId != 0x68) {
    if (!writeReg(REG_ACCEL_CONFIG2, 0x03)) return false;
  }
  delay(50);
  uint8_t check;
  return readRegs(REG_ACCEL_CONFIG, &check, 1) && check == 0x08;
}

// Returns gyro Z noise (deg/s) measured during calibration, or -1 on failure
float calibrateGyro() {
  Serial.println();
  Serial.println("Calibrating gyro: keep the sensor COMPLETELY STILL for 6 seconds...");
  delay(1000);

  double s[3] = {0, 0, 0}, sz2 = 0;
  int good = 0;
  float a[3], g[3], t;
  for (int i = 0; i < CAL_SAMPLES; i++) {
    if (readRaw(a, g, t)) {
      for (int k = 0; k < 3; k++) s[k] += g[k];
      sz2 += (double)g[2] * g[2];
      good++;
    }
    delay(10);
  }
  if (good < CAL_SAMPLES / 2) {
    Serial.println("[ERROR] Too many failed reads during calibration. Check wiring.");
    return -1;
  }
  for (int k = 0; k < 3; k++) gyroBias[k] = s[k] / good;
  double var = sz2 / good - (double)gyroBias[2] * gyroBias[2];
  float stdZ = var > 0 ? sqrt(var) : 0;

  Serial.printf("Gyro bias (deg/s): X=%.3f  Y=%.3f  Z=%.3f\n", gyroBias[0], gyroBias[1], gyroBias[2]);
  Serial.printf("Gyro Z noise during calibration: %.3f deg/s (std dev)\n", stdZ);
  if (stdZ > 0.3) Serial.println("[WARN] Sensor seems to have moved during calibration. Type c to redo it.");
  yawDeg = 0;
  Serial.println("Calibration done. Yaw reset to 0.");
  Serial.println();
  lastSampleUs = micros();
  return stdZ;
}

// ---------- drift test ----------
void startDriftTest() {
  float stdZ = calibrateGyro();
  if (stdZ < 0 || stdZ > 0.3) {
    Serial.println("[DRIFT] Not started: gyro calibration was disturbed. Keep still and type d again.");
    return;
  }
  for (int i = 0; i < 7; i++) { dSum[i] = 0; dSum2[i] = 0; }
  driftN = 0;
  driftTempStart = tempC;
  driftYawMin = driftYawMax = 0;
  driftErrStart = errCount;
  driftRstStart = resetCount;
  yawDeg = 0;
  driftStartMs = driftLastReportMs = millis();
  driftActive = true;
  Serial.println("[DRIFT] 5-minute test started. Do NOT touch the board or the table.");
  Serial.println("[DRIFT] Progress is printed every 30 s; the summary comes at the end.");
}

void finishDriftTest() {
  driftActive = false;
  float minutes = (millis() - driftStartMs) / 60000.0;
  double mean[7], sd[7];
  for (int i = 0; i < 7; i++) {
    mean[i] = driftN ? dSum[i] / driftN : 0;
    double v = driftN ? dSum2[i] / driftN - mean[i] * mean[i] : 0;
    sd[i] = v > 0 ? sqrt(v) : 0;
  }
  float driftDpm = yawDeg / minutes;
  unsigned long errs = errCount - driftErrStart;
  unsigned long rsts = resetCount - driftRstStart;

  Serial.println();
  Serial.println("================ DRIFT TEST SUMMARY ================");
  Serial.printf("Module: IMU-%d   WHO_AM_I: 0x%02X   Accel calibration: %s\n",
                IMU_ID, chipId, accCalibrated ? "APPLIED" : "NOT APPLIED (defaults)");
  Serial.printf("Duration: %.1f min   Samples: %lu\n", minutes, driftN);
  Serial.printf("Yaw drift: %+.2f deg total = %+.2f deg/min   (range %.2f to %.2f)\n",
                yawDeg, driftDpm, driftYawMin, driftYawMax);
  Serial.printf("Gyro mean after bias (deg/s): X %+.3f  Y %+.3f  Z %+.3f\n", mean[4], mean[5], mean[6]);
  Serial.printf("Gyro noise std (deg/s):       X %.3f   Y %.3f   Z %.3f\n", sd[4], sd[5], sd[6]);
  Serial.printf("Accel mean (g):  X %+.4f  Y %+.4f  Z %+.4f   |a| %.4f\n", mean[0], mean[1], mean[2], mean[3]);
  Serial.printf("Accel noise std (g): X %.4f  Y %.4f  Z %.4f   |a| %.4f\n", sd[0], sd[1], sd[2], sd[3]);
  Serial.printf("Temperature: %.1f -> %.1f C\n", driftTempStart, tempC);
  Serial.printf("I2C errors: %lu   Resets: %lu\n", errs, rsts);
  Serial.println("---------------- CHECKS ----------------");
  Serial.printf("[%s] Connection: 0 errors and 0 resets\n", (errs == 0 && rsts == 0) ? "PASS" : "FAIL");
  Serial.printf("[%s] Yaw drift <= %.1f deg/min (got %.2f)\n",
                fabs(driftDpm) <= PASS_MAX_DRIFT_DPM ? "PASS" : "FAIL", PASS_MAX_DRIFT_DPM, fabs(driftDpm));
  Serial.printf("[%s] Gyro Z noise <= %.2f deg/s (got %.3f)\n",
                sd[6] <= PASS_MAX_GZ_STD ? "PASS" : "FAIL", PASS_MAX_GZ_STD, sd[6]);
  if (accCalibrated) {
    Serial.printf("[%s] |a| within %.2f g of 1.00 (got %.4f)\n",
                  fabs(mean[3] - 1.0) <= PASS_MAX_AMAG_ERR ? "PASS" : "FAIL", PASS_MAX_AMAG_ERR, mean[3]);
  } else {
    Serial.println("[----] |a| check skipped: accelerometer not calibrated for this module yet");
  }
  if (sd[3] > 0.02) Serial.println("[WARN] |a| varied a lot - the board was probably moved or bumped.");
  Serial.println("====================================================");
  Serial.println("Screenshot or copy ONLY this summary block.");
  Serial.println();
}

void handleSerialCommands() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'r' || c == 'R') {
      yawDeg = 0;
      Serial.println(">> Yaw reset to 0");
    } else if (c == 'c' || c == 'C') {
      driftActive = false;
      calibrateGyro();
    } else if (c == 'd' || c == 'D') {
      startDriftTest();
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);

  Serial.println();
  Serial.printf("HillGuard Stage 4 - Test B v2: IMU readings (sketch set for IMU-%d)\n", IMU_ID);

  accOff   = (IMU_ID == 2) ? ACC_OFF_IMU2   : ACC_OFF_IMU1;
  accScale = (IMU_ID == 2) ? ACC_SCALE_IMU2 : ACC_SCALE_IMU1;
  accCalibrated = false;
  for (int k = 0; k < 3; k++) {
    if (accOff[k] != 0.0 || accScale[k] != 1.0) accCalibrated = true;
  }
  if (accCalibrated) {
    Serial.printf("Accel calibration for IMU-%d: offset %+.4f %+.4f %+.4f, scale %.4f %.4f %.4f\n",
                  IMU_ID, accOff[0], accOff[1], accOff[2], accScale[0], accScale[1], accScale[2]);
  } else {
    Serial.printf("[WARN] No accel calibration entered for IMU-%d - readings are RAW.\n", IMU_ID);
  }

  if (!findMpu()) {
    Serial.println("[ERROR] IMU not found at 0x68 or 0x69. Run the scanner first.");
    while (true) delay(1000);
  }
  readRegs(REG_WHO_AM_I, &chipId, 1);
  Serial.printf("IMU found at 0x%02X, WHO_AM_I = 0x%02X (%s)\n", mpuAddr, chipId,
                chipId == 0x68 ? "MPU-6050" : (chipId == 0x70 ? "MPU-6500 family" : "unknown variant"));

  if (!configureMpu()) {
    Serial.println("[ERROR] Could not configure the IMU.");
    while (true) delay(1000);
  }
  Serial.println("Configured: +/-4 g, +/-500 deg/s, ~44 Hz filter, 100 Hz sampling, I2C 100 kHz.");
  Serial.println("Commands: r = reset yaw, c = recalibrate gyro, d = 5-minute drift test");

  calibrateGyro();
  lastPrintMs = millis();
  lastCheckMs = millis();
}

void loop() {
  handleSerialCommands();

  // ---- sample at 100 Hz ----
  unsigned long nowUs = micros();
  if (nowUs - lastSampleUs >= SAMPLE_US) {
    float dt = (nowUs - lastSampleUs) / 1000000.0;
    lastSampleUs = nowUs;

    float a[3], g[3], t;
    if (readRaw(a, g, t)) {
      ax = (a[0] - accOff[0]) / accScale[0];
      ay = (a[1] - accOff[1]) / accScale[1];
      az = (a[2] - accOff[2]) / accScale[2];
      tempC = t;
      gx = g[0] - gyroBias[0];
      gy = g[1] - gyroBias[1];
      gz = g[2] - gyroBias[2];
      yawDeg += gz * dt;
      consecutiveErr = 0;

      if (driftActive) {
        float amag = sqrt(ax * ax + ay * ay + az * az);
        float v[7] = {ax, ay, az, amag, gx, gy, gz};
        for (int i = 0; i < 7; i++) { dSum[i] += v[i]; dSum2[i] += (double)v[i] * v[i]; }
        driftN++;
        if (yawDeg < driftYawMin) driftYawMin = yawDeg;
        if (yawDeg > driftYawMax) driftYawMax = yawDeg;
      }
    } else {
      errCount++;
      consecutiveErr++;
      if (consecutiveErr == 10) {
        Serial.println("[ERROR] IMU stopped responding (10 failed reads). Check SDA/SCL/power.");
      }
    }
  }

  // ---- once per second: make sure the chip still has our settings ----
  if (millis() - lastCheckMs >= 1000) {
    lastCheckMs = millis();
    uint8_t cfg = 0;
    if (!readRegs(REG_ACCEL_CONFIG, &cfg, 1)) {
      errCount++;
    } else if (cfg != 0x08) {
      resetCount++;
      Serial.printf("[WARN] IMU settings lost (ACCEL_CONFIG=0x%02X). Power glitch / loose VCC or GND? Reconfiguring...\n", cfg);
      if (configureMpu()) Serial.println("[WARN] Reconfigured. Yaw is no longer trustworthy - type r.");
      else                Serial.println("[ERROR] Reconfigure failed.");
      lastSampleUs = micros();
    }
  }

  // ---- drift test progress / finish ----
  if (driftActive) {
    if (millis() - driftLastReportMs >= 30000) {
      driftLastReportMs = millis();
      Serial.printf("[DRIFT] %3lu / 300 s   yaw=%+.2f deg   err=%lu rst=%lu\n",
                    (millis() - driftStartMs) / 1000, yawDeg,
                    errCount - driftErrStart, resetCount - driftRstStart);
    }
    if (millis() - driftStartMs >= DRIFT_TEST_MS) finishDriftTest();
    return;   // no per-line printing during the drift test
  }

  // ---- normal printing, 5 lines per second ----
  if (millis() - lastPrintMs >= PRINT_MS) {
    lastPrintMs = millis();
    float amag  = sqrt(ax * ax + ay * ay + az * az);
    float roll  = atan2(ay, az) * 180.0 / PI;
    float pitch = atan2(-ax, sqrt(ay * ay + az * az)) * 180.0 / PI;
    Serial.printf("ax:%.3f,ay:%.3f,az:%.3f,amag:%.3f,"
                  "gx:%.2f,gy:%.2f,gz:%.2f,"
                  "pitch:%.1f,roll:%.1f,yaw:%.1f,temp:%.1f,err:%lu,rst:%lu\n",
                  ax, ay, az, amag, gx, gy, gz, pitch, roll, yawDeg, tempC, errCount, resetCount);
  }
}
