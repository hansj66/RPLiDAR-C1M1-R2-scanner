// BNO055 -> UART streamer for ESP32-S3.
//
// Wiring: SDA=GPIO8, SCL=GPIO9, RST=GPIO10.
//
// Output (115200 baud, one line per sample, ~100 Hz):
//   Q,<w>,<x>,<y>,<z>,<heading>,<roll>,<pitch>,<sys>,<gyr>,<acc>,<mag>,<ax>,<ay>,<az>
// Quaternion is unit-normalised, Euler angles in degrees, calibration 0..3,
// acceleration (gravity + motion, offset-compensated) in m/s^2.
// Lines starting with '#' are informational.
//
// Calibration offsets are saved to flash (NVS) and restored on every boot.
// They are saved automatically once gyro and mag reach 3 (and the accelerometer
// is calibrated, either by the BNO055 itself or by our own 6-position routine).
//
// Serial commands:
//   a  start 6-position accelerometer calibration (our own, not Bosch's)
//   x  cancel accelerometer calibration
//   s  save current offsets now
//   c  clear all stored offsets
//   r  dump raw sensor registers

#include <Arduino.h>
#include <Preferences.h>
#include <Wire.h>

static const int PIN_SDA = 8;
static const int PIN_SCL = 9;
static const int PIN_RST = 10;

static uint8_t addr = 0x28;

// BNO055 registers (page 0)
enum : uint8_t {
  REG_CHIP_ID = 0x00,
  REG_PAGE_ID = 0x07,
  REG_ACC_DATA = 0x08,  // x, y, z (6 bytes), 1 m/s^2 = 100 LSB
  REG_GYR_DATA = 0x14,  // x, y, z (6 bytes), 1 dps = 16 LSB
  REG_EUL_H = 0x1A,     // heading, roll, pitch (6 bytes), 1/16 deg
  REG_QUA_W = 0x20,     // w, x, y, z (8 bytes), 1/16384
  REG_CALIB_STAT = 0x35,
  REG_ST_RESULT = 0x36,
  REG_SYS_STATUS = 0x39,
  REG_SYS_ERR = 0x3A,
  REG_UNIT_SEL = 0x3B,
  REG_OPR_MODE = 0x3D,
  REG_PWR_MODE = 0x3E,
  REG_SYS_TRIGGER = 0x3F,
  REG_OFFSETS = 0x55,  // accel(6) mag(6) gyro(6) acc radius(2) mag radius(2); CONFIG mode only
};

enum : uint8_t {
  MODE_CONFIG = 0x00,
  MODE_AMG = 0x07,  // raw accel + mag + gyro, no fusion
  MODE_NDOF = 0x0C,
};

static const size_t OFFSETS_LEN = 22;
static const size_t ACC_OFFSETS_LEN = 6;
static Preferences prefs;
static bool savedThisBoot = false;

// ---------------------------------------------------------------- I2C helpers

static bool writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static bool writeRegs(uint8_t reg, const uint8_t *buf, size_t n) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(buf, n);
  return Wire.endTransmission() == 0;
}

static bool readRegs(uint8_t reg, uint8_t *buf, size_t n) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)addr, (int)n) != (int)n) return false;
  for (size_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

static int readReg(uint8_t reg) {
  uint8_t v;
  return readRegs(reg, &v, 1) ? v : -1;
}

static inline int16_t le16(const uint8_t *p) {
  return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static inline void putLe16(uint8_t *p, int16_t v) {
  p[0] = (uint16_t)v & 0xFF;
  p[1] = ((uint16_t)v >> 8) & 0xFF;
}

static void setMode(uint8_t mode) {
  writeReg(REG_OPR_MODE, mode);
  delay(mode == MODE_CONFIG ? 25 : 20);  // datasheet: 19 ms to CONFIG, 7 ms from CONFIG
}

// ---------------------------------------------------------------- offsets in flash

static bool hasAccOffsets() { return prefs.getBytesLength("accoff") == ACC_OFFSETS_LEN; }

// Must be called in CONFIG mode.
static void restoreOffsets() {
  uint8_t off[OFFSETS_LEN];
  if (prefs.getBytesLength("offsets") == OFFSETS_LEN &&
      prefs.getBytes("offsets", off, OFFSETS_LEN) == OFFSETS_LEN) {
    writeRegs(REG_OFFSETS, off, OFFSETS_LEN);
    Serial.println("# restored calibration offsets from flash");
  } else {
    Serial.println("# no stored gyro/mag calibration yet");
  }
  // Our own accelerometer offsets take precedence over whatever the BNO055 estimated.
  uint8_t acc[ACC_OFFSETS_LEN];
  if (hasAccOffsets() && prefs.getBytes("accoff", acc, ACC_OFFSETS_LEN) == ACC_OFFSETS_LEN) {
    writeRegs(REG_OFFSETS, acc, ACC_OFFSETS_LEN);
    Serial.printf("# restored accel offsets %d %d %d (0.01 m/s^2)\n", le16(acc), le16(acc + 2),
                  le16(acc + 4));
  } else {
    Serial.println("# no stored accel calibration, send 'a' (or press C in the app) to calibrate");
  }
}

// Reads all offsets from the chip and stores them. Leaves the chip in NDOF mode.
static void saveOffsets() {
  uint8_t off[OFFSETS_LEN];
  setMode(MODE_CONFIG);
  bool ok = readRegs(REG_OFFSETS, off, OFFSETS_LEN);
  if (ok && hasAccOffsets()) {
    // The BNO055's background calibration may have nudged the accel offsets: put ours back.
    prefs.getBytes("accoff", off, ACC_OFFSETS_LEN);
    writeRegs(REG_OFFSETS, off, ACC_OFFSETS_LEN);
  }
  setMode(MODE_NDOF);
  if (!ok) {
    Serial.println("# ERROR: failed to read calibration offsets");
    return;
  }
  prefs.putBytes("offsets", off, OFFSETS_LEN);
  savedThisBoot = true;
  Serial.print("# saved calibration offsets:");
  for (size_t i = 0; i < OFFSETS_LEN; i++) Serial.printf(" %02X", off[i]);
  Serial.println();
}

// ---------------------------------------------------------------- BNO055 init

static bool probe() {
  for (uint8_t a : {0x28, 0x29}) {
    addr = a;
    if (readReg(REG_CHIP_ID) == 0xA0) return true;
  }
  return false;
}

static bool initBno() {
  pinMode(PIN_RST, OUTPUT);
  digitalWrite(PIN_RST, LOW);
  delay(10);
  digitalWrite(PIN_RST, HIGH);
  delay(700);  // datasheet: 650 ms POR time

  uint32_t t0 = millis();
  while (!probe()) {
    if (millis() - t0 > 2000) return false;
    delay(50);
  }
  Serial.printf("# BNO055 found at 0x%02X\n", addr);

  setMode(MODE_CONFIG);
  writeReg(REG_PAGE_ID, 0);
  writeReg(REG_PWR_MODE, 0x00);  // normal
  delay(10);
  // Units: degrees, dps, m/s^2, Celsius, Android orientation convention
  writeReg(REG_UNIT_SEL, 0x80);
  writeReg(REG_SYS_TRIGGER, 0x00);  // internal oscillator
  delay(10);
  restoreOffsets();
  setMode(MODE_NDOF);
  return true;
}

// ---------------------------------------------------------------- accel calibration
//
// Rest the sensor on each of its 6 faces. Whenever it has been still for 1.5 s with
// one axis pointing (roughly) straight up or down, the average reading is recorded for
// that face. Offset per axis = (reading facing up + reading facing down) / 2.

static const char *const POSE_NAMES[6] = {"X+", "X-", "Y+", "Y-", "Z+", "Z-"};

struct AccCal {
  bool active = false;
  bool have[6] = {};
  int32_t pose[6][3] = {};  // averaged readings, LSB (0.01 m/s^2)
  int64_t sum[3] = {};
  int16_t lo[3], hi[3];
  int count = 0;
  bool needMove = false;
  uint32_t started = 0, lastHint = 0;
} acc;

static const int STILL_SAMPLES = 150;  // 1.5 s at 100 Hz
static const int GYRO_STILL = 3 * 16;  // 3 dps
static const int ACC_JITTER = 30;      // 0.3 m/s^2 peak-to-peak

static void accCalResetWindow() {
  acc.count = 0;
  for (int i = 0; i < 3; i++) {
    acc.sum[i] = 0;
    acc.lo[i] = INT16_MAX;
    acc.hi[i] = INT16_MIN;
  }
}

static void accCalPrintRemaining() {
  Serial.print("# acccal: remaining faces:");
  for (int i = 0; i < 6; i++)
    if (!acc.have[i]) Serial.printf(" %s", POSE_NAMES[i]);
  Serial.println(" (axis pointing UP)");
}

static void accCalStart() {
  acc = AccCal();
  acc.active = true;
  acc.started = acc.lastHint = millis();
  accCalResetWindow();
  // Zero the accel offsets so we measure the uncompensated sensor, then run without fusion
  // so the BNO055's own calibration cannot interfere.
  setMode(MODE_CONFIG);
  uint8_t zero[ACC_OFFSETS_LEN] = {};
  writeRegs(REG_OFFSETS, zero, ACC_OFFSETS_LEN);
  setMode(MODE_AMG);
  Serial.println("# acccal: started. Rest the sensor on each of its 6 faces, still for ~2 s each.");
  accCalPrintRemaining();
}

static void accCalStop(const char *why) {
  acc.active = false;
  setMode(MODE_CONFIG);
  restoreOffsets();
  setMode(MODE_NDOF);
  Serial.printf("# acccal: %s\n", why);
}

static void accCalFinish() {
  int16_t off[3];
  bool ok = true;
  for (int i = 0; i < 3; i++) {
    int32_t up = acc.pose[2 * i][i], down = acc.pose[2 * i + 1][i];
    off[i] = (int16_t)((up + down) / 2);
    float scale = (up - down) / 200.0f;
    Serial.printf("# acccal: axis %c  up %.2f  down %.2f  ->  offset %.2f m/s^2, 1 g reads %.2f m/s^2\n",
                  "XYZ"[i], up / 100.0f, down / 100.0f, off[i] / 100.0f, scale);
    if (abs(off[i]) > 500 || scale < 8.0f || scale > 11.5f) ok = false;
  }
  if (!ok) {
    accCalStop("FAILED: results out of range, nothing saved");
    return;
  }
  uint8_t buf[ACC_OFFSETS_LEN];
  for (int i = 0; i < 3; i++) putLe16(buf + 2 * i, off[i]);
  prefs.putBytes("accoff", buf, ACC_OFFSETS_LEN);
  acc.active = false;
  Serial.println("# acccal: done, accel offsets saved");
  // Write offsets to the chip and store the full set (gyro/mag included). Ends in NDOF.
  setMode(MODE_CONFIG);
  restoreOffsets();
  saveOffsets();
}

static void accCalTick() {
  if (millis() - acc.started > 5 * 60 * 1000) {
    accCalStop("timed out, cancelled");
    return;
  }
  uint8_t a[6], g[6];
  if (!readRegs(REG_ACC_DATA, a, 6) || !readRegs(REG_GYR_DATA, g, 6)) return;

  int16_t av[3] = {le16(a), le16(a + 2), le16(a + 4)};
  bool still = true;
  for (int i = 0; i < 3; i++)
    if (abs(le16(g + 2 * i)) > GYRO_STILL) still = false;
  for (int i = 0; i < 3 && still; i++) {
    acc.lo[i] = min(acc.lo[i], av[i]);
    acc.hi[i] = max(acc.hi[i], av[i]);
    if (acc.hi[i] - acc.lo[i] > ACC_JITTER) still = false;
  }
  if (!still) {
    acc.needMove = false;
    accCalResetWindow();
    return;
  }
  if (acc.needMove) {
    accCalResetWindow();
    return;
  }
  for (int i = 0; i < 3; i++) acc.sum[i] += av[i];
  if (++acc.count < STILL_SAMPLES) return;

  int32_t avg[3];
  for (int i = 0; i < 3; i++) avg[i] = (int32_t)(acc.sum[i] / acc.count);
  accCalResetWindow();
  acc.needMove = true;  // require movement before the next recording

  int dom = 0;
  for (int i = 1; i < 3; i++)
    if (abs(avg[i]) > abs(avg[dom])) dom = i;
  float norm = sqrtf((float)avg[0] * avg[0] + (float)avg[1] * avg[1] + (float)avg[2] * avg[2]);
  if (abs(avg[dom]) < 0.9f * norm) {
    Serial.println("# acccal: sensor is tilted, rest it flat on one face");
    return;
  }
  int p = 2 * dom + (avg[dom] > 0 ? 0 : 1);
  Serial.printf("# acccal: %s %s: %.2f %.2f %.2f\n", POSE_NAMES[p], acc.have[p] ? "updated" : "recorded",
                avg[0] / 100.0f, avg[1] / 100.0f, avg[2] / 100.0f);
  acc.have[p] = true;
  for (int i = 0; i < 3; i++) acc.pose[p][i] = avg[i];

  for (int i = 0; i < 6; i++)
    if (!acc.have[i]) {
      accCalPrintRemaining();
      return;
    }
  accCalFinish();
}

// ---------------------------------------------------------------- main

void setup() {
  Serial.begin(115200);
  delay(100);
  Serial.println("# bno055 streamer starting");
  prefs.begin("bno055", false);

  Wire.begin(PIN_SDA, PIN_SCL, 100000);
  Wire.setTimeOut(50);  // BNO055 uses clock stretching

  while (!initBno()) {
    Serial.println("# ERROR: BNO055 not found, retrying");
    delay(1000);
  }
}

static void handleCommands() {
  while (Serial.available()) {
    switch (Serial.read()) {
      case 'a':
        accCalStart();
        break;
      case 'x':
        if (acc.active) accCalStop("cancelled");
        break;
      case 's':
        if (!acc.active) saveOffsets();
        break;
      case 'c':
        prefs.remove("offsets");
        prefs.remove("accoff");
        Serial.println("# cleared stored calibration");
        break;
      case 'r': {
        uint8_t raw[18];
        if (readRegs(REG_ACC_DATA, raw, sizeof(raw))) {
          Serial.printf("# raw acc %d %d %d  mag %d %d %d  gyr %d %d %d\n", le16(raw), le16(raw + 2),
                        le16(raw + 4), le16(raw + 6), le16(raw + 8), le16(raw + 10), le16(raw + 12),
                        le16(raw + 14), le16(raw + 16));
        }
        Serial.printf("# opr_mode %02X sys_status %02X sys_err %02X selftest %02X\n",
                      readReg(REG_OPR_MODE), readReg(REG_SYS_STATUS), readReg(REG_SYS_ERR),
                      readReg(REG_ST_RESULT));
        break;
      }
    }
  }
}

void loop() {
  handleCommands();

  static uint32_t next = 0;
  static int failures = 0;
  uint32_t now = millis();
  if ((int32_t)(now - next) < 0) return;
  next = now + 10;  // 100 Hz

  if (acc.active) {
    accCalTick();
    return;
  }

  // 0x08..0x27: accel, mag, gyro, euler, quaternion in one read.
  uint8_t b[32];
  int cal = readReg(REG_CALIB_STAT);
  if (!readRegs(REG_ACC_DATA, b, sizeof(b)) || cal < 0) {
    if (++failures > 20) {
      Serial.println("# I2C failures, reinitialising");
      initBno();
      failures = 0;
    }
    return;
  }
  failures = 0;

  int cs = (cal >> 6) & 3, cg = (cal >> 4) & 3, ca = (cal >> 2) & 3, cm = cal & 3;
  if (!savedThisBoot && cg == 3 && cm == 3 && (ca == 3 || hasAccOffsets())) saveOffsets();

  float ax = le16(b + 0) / 100.0f, ay = le16(b + 2) / 100.0f, az = le16(b + 4) / 100.0f;
  const uint8_t *e = b + (REG_EUL_H - REG_ACC_DATA);
  const uint8_t *q = b + (REG_QUA_W - REG_ACC_DATA);
  float heading = le16(e + 0) / 16.0f, roll = le16(e + 2) / 16.0f, pitch = le16(e + 4) / 16.0f;
  const float qs = 1.0f / 16384.0f;
  float qw = le16(q) * qs, qx = le16(q + 2) * qs, qy = le16(q + 4) * qs, qz = le16(q + 6) * qs;

  Serial.printf("Q,%.5f,%.5f,%.5f,%.5f,%.2f,%.2f,%.2f,%d,%d,%d,%d,%.2f,%.2f,%.2f\n", qw, qx, qy, qz,
                heading, roll, pitch, cs, cg, ca, cm, ax, ay, az);
}
