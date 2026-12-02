// =============================================================
// HillGuard V2V Safety Beacon - Stage 4, Test C
// Six-face accelerometer calibration for ONE IMU module.
//
// What it does:
//   1. Asks you to place the module on each of its 6 faces.
//   2. Averages 4 s of still data per face.
//   3. Calculates an offset and a scale factor for each axis:
//        corrected = (raw - offset) / scale
//   4. Prints the values ready to paste into hillguard_imu_read.ino.
//   5. Then shows corrected readings live so you can verify them.
//
// Wiring: VCC -> 3V3, GND -> GND, SCL -> GPIO22, SDA -> GPIO21
// No external library. Serial Monitor: 115200 baud, line ending "New Line".
// Press Enter (send an empty line) to continue at each step.
// Type  a  + Enter at the end to start again.
// =============================================================

#include <Wire.h>
#include <math.h>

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

const float ACC_COUNTS_PER_G    = 8192.0;  // +/-4 g  (must match the read sketch)
const float GYRO_COUNTS_PER_DPS = 65.5;    // +/-500 deg/s

const int   SAMPLES_PER_FACE   = 400;      // 4 s at 100 Hz
const float MAX_MAG_STD_G      = 0.010;    // above this = board was moving
const float CROSS_AXIS_WARN_G  = 0.15;     // other axes larger than this = not square
const float CROSS_AXIS_FAIL_G  = 0.30;

uint8_t mpuAddr = 0x68;
uint8_t chipId  = 0;

// Face order: Z+, Z-, X+, X-, Y+, Y-
const char *FACE_NAMES[6] = {
  "Z UP    : flat on the table, chip facing UP",
  "Z DOWN  : upside down, chip facing the table",
  "X UP    : standing on an edge, X arrow pointing to the SKY",
  "X DOWN  : standing on an edge, X arrow pointing to the FLOOR",
  "Y UP    : standing on an edge, Y arrow pointing to the SKY",
  "Y DOWN  : standing on an edge, Y arrow pointing to the FLOOR"
};
const int  FACE_AXIS[6] = {2, 2, 0, 0, 1, 1};
const int  FACE_SIGN[6] = {+1, -1, +1, -1, +1, -1};
const char AXIS_NAME[3] = {'X', 'Y', 'Z'};

float faceAcc[6][3];
float faceGyro[6][3];
float faceTemp[6];

float accOff[3]   = {0, 0, 0};
float accScale[3] = {1, 1, 1};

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

// Returns true if the chip still has our settings. If it reset (power glitch /
// loose wire) it falls back to +/-2 g, which makes every reading 2x too big.
// In that case: reconfigure and return false so the face is measured again.
bool configStillOk(const char *when) {
  uint8_t cfg = 0;
  bool ok = readRegs(REG_ACCEL_CONFIG, &cfg, 1);
  if (ok && cfg == 0x08) return true;
  Serial.printf("  [FAIL] IMU lost its settings %s (ACCEL_CONFIG=%s0x%02X).\n",
                when, ok ? "" : "read failed, ", cfg);
  Serial.println("         This is a power/contact glitch - check VCC, GND, SDA, SCL.");
  Serial.println("         Reconfiguring; this face will be measured again.");
  delay(200);
  configureMpu();
  delay(500);
  return false;
}

void waitForEnter() {
  while (Serial.available()) Serial.read();
  while (!Serial.available()) delay(10);
  delay(50);
  while (Serial.available()) Serial.read();
}

// Measures one face. Returns true if the data is good.
bool measureFace(int f) {
  double sa[3] = {0, 0, 0}, sg[3] = {0, 0, 0}, sMag = 0, sMag2 = 0, sT = 0;
  int good = 0;
  float a[3], g[3], t;

  if (!configStillOk("before this face")) return false;

  for (int n = 0; n < SAMPLES_PER_FACE; n++) {
    if (readRaw(a, g, t)) {
      for (int k = 0; k < 3; k++) { sa[k] += a[k]; sg[k] += g[k]; }
      double m = sqrt((double)a[0] * a[0] + (double)a[1] * a[1] + (double)a[2] * a[2]);
      sMag += m; sMag2 += m * m; sT += t;
      good++;
    }
    delay(10);
  }

  if (good < SAMPLES_PER_FACE * 9 / 10) {
    Serial.printf("  [FAIL] Only %d of %d reads succeeded. Check wiring, then retry.\n",
                  good, SAMPLES_PER_FACE);
    configStillOk("after failed reads");
    return false;
  }
  if (!configStillOk("during this face")) return false;

  for (int k = 0; k < 3; k++) {
    faceAcc[f][k]  = sa[k] / good;
    faceGyro[f][k] = sg[k] / good;
  }
  faceTemp[f] = sT / good;

  double meanMag = sMag / good;
  double var = sMag2 / good - meanMag * meanMag;
  float stdMag = var > 0 ? sqrt(var) : 0;

  Serial.printf("  Raw average: ax=%+.4f  ay=%+.4f  az=%+.4f  (|a|=%.4f, noise %.4f g, %.1f C)\n",
                faceAcc[f][0], faceAcc[f][1], faceAcc[f][2], meanMag, stdMag, faceTemp[f]);

  if (meanMag > 1.5 || meanMag < 0.5) {
    Serial.println("  [FAIL] |a| is far from 1 g - the IMU is probably in the wrong range");
    Serial.println("         after a reset. Reconfiguring; measure this face again.");
    configureMpu();
    delay(500);
    return false;
  }

  if (stdMag > MAX_MAG_STD_G) {
    Serial.println("  [FAIL] The board moved during the measurement. Hold it still and retry.");
    return false;
  }

  int axis = FACE_AXIS[f];
  if (faceAcc[f][axis] * FACE_SIGN[f] < 0.5) {
    Serial.printf("  [FAIL] Expected %c to read about %s1 g, but it reads %+.3f g.\n",
                  AXIS_NAME[axis], FACE_SIGN[f] > 0 ? "+" : "-", faceAcc[f][axis]);
    Serial.println("         Wrong face. Check the arrow direction and retry.");
    return false;
  }

  for (int k = 0; k < 3; k++) {
    if (k == axis) continue;
    float v = fabs(faceAcc[f][k]);
    if (v > CROSS_AXIS_FAIL_G) {
      Serial.printf("  [FAIL] %c reads %+.3f g - the board is clearly tilted. Square it up and retry.\n",
                    AXIS_NAME[k], faceAcc[f][k]);
      return false;
    }
    if (v > CROSS_AXIS_WARN_G) {
      Serial.printf("  [WARN] %c reads %+.3f g - the board may be slightly tilted (accepted).\n",
                    AXIS_NAME[k], faceAcc[f][k]);
    }
  }
  Serial.println("  [OK] Face accepted.");
  return true;
}

void runCalibration() {
  Serial.println();
  Serial.println("=================================================");
  Serial.println(" SIX-FACE ACCELEROMETER CALIBRATION");
  Serial.println("=================================================");
  Serial.println("For each face: place the board, let go, press Enter, and do not");
  Serial.println("touch anything for 6 seconds. Use a book or box edge to hold the");
  Serial.println("board upright and square for the X and Y faces.");

  for (int f = 0; f < 6; f++) {
    bool ok = false;
    while (!ok) {
      Serial.println();
      Serial.printf("Face %d of 6 -> %s\n", f + 1, FACE_NAMES[f]);
      Serial.println("  Place the board, then press Enter...");
      waitForEnter();
      Serial.println("  Settling 2 s...");
      delay(2000);
      Serial.println("  Measuring 4 s - do not touch...");
      ok = measureFace(f);
    }
  }

  // ---- compute offset and scale for each axis ----
  // Face pairs: Z = faces 0/1, X = faces 2/3, Y = faces 4/5
  const int plusFace[3]  = {2, 4, 0};
  const int minusFace[3] = {3, 5, 1};
  for (int k = 0; k < 3; k++) {
    float plus  = faceAcc[plusFace[k]][k];
    float minus = faceAcc[minusFace[k]][k];
    accOff[k]   = (plus + minus) / 2.0;
    accScale[k] = (plus - minus) / 2.0;
  }

  float tMin = faceTemp[0], tMax = faceTemp[0];
  float gb[3] = {0, 0, 0};
  for (int f = 0; f < 6; f++) {
    tMin = min(tMin, faceTemp[f]);
    tMax = max(tMax, faceTemp[f]);
    for (int k = 0; k < 3; k++) gb[k] += faceGyro[f][k] / 6.0;
  }

  Serial.println();
  Serial.println("=================================================");
  Serial.printf(" RESULTS  (WHO_AM_I 0x%02X, temperature %.1f-%.1f C)\n", chipId, tMin, tMax);
  Serial.println("=================================================");
  Serial.println("Raw face averages (g):");
  for (int f = 0; f < 6; f++) {
    Serial.printf("  %-7.7s ax=%+.4f  ay=%+.4f  az=%+.4f\n",
                  FACE_NAMES[f], faceAcc[f][0], faceAcc[f][1], faceAcc[f][2]);
  }
  Serial.println();
  Serial.println("Per-axis correction  ->  corrected = (raw - offset) / scale");
  bool suspicious = false;
  for (int k = 0; k < 3; k++) {
    Serial.printf("  %c: offset = %+.4f g   scale = %.4f  (raw reads %.1f%% %s)\n",
                  AXIS_NAME[k], accOff[k], accScale[k],
                  fabs(accScale[k] - 1.0) * 100.0, accScale[k] >= 1.0 ? "high" : "low");
    if (accScale[k] < 0.7 || accScale[k] > 1.3 || fabs(accOff[k]) > 0.3) suspicious = true;
  }
  Serial.printf("Gyro bias (average over faces, deg/s): X=%+.3f  Y=%+.3f  Z=%+.3f\n",
                gb[0], gb[1], gb[2]);
  if (suspicious) {
    Serial.println("[WARN] A scale is outside 0.7-1.3 or an offset is above 0.3 g.");
    Serial.println("       Repeat the calibration once. If the numbers come back the");
    Serial.println("       same, the module is consistent and the correction is valid.");
  }

  Serial.println();
  Serial.println("----- COPY THESE TWO LINES into hillguard_imu_read.ino -----");
  Serial.println("----- (replace the lines for the IMU you just measured) --");
  Serial.printf("const float ACC_OFF_IMUx[3]   = {%+.4f, %+.4f, %+.4f};\n",
                accOff[0], accOff[1], accOff[2]);
  Serial.printf("const float ACC_SCALE_IMUx[3] = {%.4f, %.4f, %.4f};\n",
                accScale[0], accScale[1], accScale[2]);
  Serial.println("----------------------------------------------------------");
  Serial.println("Change x to 1 or 2 to match the module label.");
  Serial.println();
  Serial.println("VERIFY: corrected readings follow. Put the board in ANY still position.");
  Serial.println("|a| should read 1.00 (within about 0.02) in every position.");
  Serial.println("Type a + Enter to calibrate again.");
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);

  Serial.println();
  Serial.println("HillGuard Stage 4 - Test C: six-face accelerometer calibration");

  if (!findMpu()) {
    Serial.println("[ERROR] IMU not found at 0x68 or 0x69. Check wiring and run the scanner.");
    while (true) delay(1000);
  }
  readRegs(REG_WHO_AM_I, &chipId, 1);
  Serial.printf("IMU found at 0x%02X, WHO_AM_I = 0x%02X\n", mpuAddr, chipId);

  if (!configureMpu()) {
    Serial.println("[ERROR] Could not configure the IMU.");
    while (true) delay(1000);
  }
  Serial.println("Configured: +/-4 g, +/-500 deg/s, ~44 Hz filter (same as the read sketch).");
  Serial.println("Write down which module is connected (IMU-1 or IMU-2), then press Enter to begin.");
  waitForEnter();

  runCalibration();
}

void loop() {
  static unsigned long lastPrint = 0;

  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'a' || c == 'A') {
      runCalibration();
      return;
    }
  }

  if (millis() - lastPrint >= 300) {
    lastPrint = millis();
    float a[3], g[3], t;
    if (!readRaw(a, g, t)) {
      Serial.println("[ERROR] Read failed.");
      return;
    }
    uint8_t cfg = 0;
    if (readRegs(REG_ACCEL_CONFIG, &cfg, 1) && cfg != 0x08) {
      Serial.println("[WARN] IMU reset detected (wiring glitch). Reconfiguring - verify values were 2x wrong just now.");
      configureMpu();
      return;
    }
    float c[3];
    for (int k = 0; k < 3; k++) c[k] = (a[k] - accOff[k]) / accScale[k];
    float rawMag = sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    float corMag = sqrt(c[0] * c[0] + c[1] * c[1] + c[2] * c[2]);
    Serial.printf("corrected ax=%+.3f ay=%+.3f az=%+.3f  |a|=%.3f   (raw |a|=%.3f)\n",
                  c[0], c[1], c[2], corMag, rawMag);
  }
}
