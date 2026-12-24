// SPDX-License-Identifier: MIT
// Tech-006 Handshake-Sphere | ESP32 Node Firmware (61Zero Laboratory)
#include <Arduino.h>
#include <math.h>
#include <Wire.h>
#include <Adafruit_BNO08x.h>

#define TEST_OMEGA_SIM 1 // 1 = стендовый синус 0.5 Гц + G-спайк; 0 = боевой режим с BNO085

const float DT = 0.01f;             // Цикл управления 100 Гц
const float DELTA_MAX_DEG = 15.0f;  // Предел отклонения факела ОВТ
const float AUTH_FRAC = 0.04f;      // Бюджет расхода ОВТ (4% от общего)
const float MDOT_TOTAL = 0.425f;    // Номинал ФРКС-1000 (кг/с)
const uint32_t IMU_TIMEOUT_MS = 50; // Watchdog таймаут датчиков

struct Quat { float w, x, y, z; };
struct Vec3 { float x, y, z; };

Adafruit_BNO08x bnoBase(-1);
Adafruit_BNO08x bnoWrist(-1);

Quat lastQBase = {1.0f, 0.0f, 0.0f, 0.0f};
Quat lastQWrist = {1.0f, 0.0f, 0.0f, 0.0f};
float lastGLoad = 1.0f;
float lastOmegaWrist = 0.0f;

// Биквадратный Notch-фильтр (f0 = 10 Гц, Q = 5.0, Fs = 100 Гц)
struct BiquadNotch {
  float b0, b1, b2, a1, a2, z1 = 0, z2 = 0;
  void init(float f0 = 10.0f, float Q = 5.0f, float fs = 100.0f) {
    float w0 = 2.0f * PI * f0 / fs, alpha = sinf(w0) / (2.0f * Q), cw = cosf(w0);
    float a0 = 1.0f + alpha;
    b0 = 1.0f / a0; b1 = (-2.0f * cw) / a0; b2 = 1.0f / a0;
    a1 = (-2.0f * cw) / a0; a2 = (1.0f - alpha) / a0;
  }
  float step(float x) {
    float y = b0 * x + z1;
    z1 = b1 * x - a1 * y + z2;
    z2 = b2 * x - a2 * y;
    return y;
  }
};

Quat q_norm(Quat q) {
  float n = sqrtf(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);
  return (n > 1e-6f) ? Quat{q.w/n, q.x/n, q.y/n, q.z/n} : Quat{1, 0, 0, 0};
}

Vec3 get_rel_hand_vec(Quat qb, Quat qw) {
  qb = q_norm(qb); qw = q_norm(qw);
  Quat qr = {
    qb.w*qw.w + qb.x*qw.x + qb.y*qw.y + qb.z*qw.z,
    qb.w*qw.x - qb.x*qw.w - qb.y*qw.z + qb.z*qw.y,
    qb.w*qw.y + qb.x*qw.z - qb.y*qw.w - qb.z*qw.x,
    qb.w*qw.z - qb.x*qw.y + qb.y*qw.x - qb.z*qw.w
  };
  Vec3 u = { 2.0f*(qr.x*qr.z + qr.w*qr.y), 2.0f*(qr.y*qr.z - qr.w*qr.x), 1.0f - 2.0f*(qr.x*qr.x + qr.y*qr.y) };
  float n = sqrtf(u.x*u.x + u.y*u.y + u.z*u.z);
  return (n > 1e-6f) ? Vec3{u.x/n, u.y/n, u.z/n} : Vec3{0, 0, 1};
}

enum State { PILOT, ASSIST, HOLD };
State state = PILOT;
float alphaCur = 1.0f, recoverTimer = 0.0f, prevOmegaFilt = 0.0f, prevAlpha = 0.0f;
Vec3 lastSafe = {0.0f, 0.0f, 1.0f};
BiquadNotch notchOmega;
uint32_t bootMs = 0, lastImuMs = 0, lastLoopMs = 0;

bool read_imu(Quat &qBase, Quat &qWrist, float &G_load, float &omegaRaw) {
#if TEST_OMEGA_SIM
  uint32_t t = millis();
  G_load = (t % 5000 > 4000) ? 6.5f : 1.0f;
  omegaRaw = 0.25f * sinf(2.0f * PI * 0.5f * (t / 1000.0f));
  qBase = {1.0f, 0.0f, 0.0f, 0.0f};
  qWrist = {1.0f, 0.0f, 0.0f, 0.0f};
  return true;
#else
  bool anyNew = false;
  sh2_SensorValue_t sv;

  if (bnoBase.wasReset()) {
    bnoBase.enableReport(SH2_ROTATION_VECTOR, 10000);
    bnoBase.enableReport(SH2_ACCELEROMETER, 10000);
  }
  while (bnoBase.getSensorEvent(&sv)) {
    anyNew = true;
    if (sv.sensorId == SH2_ROTATION_VECTOR) {
      lastQBase = {sv.un.rotationVector.real, sv.un.rotationVector.i, sv.un.rotationVector.j, sv.un.rotationVector.k};
    } else if (sv.sensorId == SH2_ACCELEROMETER) {
      float ax = sv.un.accelerometer.x, ay = sv.un.accelerometer.y, az = sv.un.accelerometer.z;
      lastGLoad = sqrtf(ax*ax + ay*ay + az*az) / 9.81f;
    }
  }

  if (bnoWrist.wasReset()) {
    bnoWrist.enableReport(SH2_ROTATION_VECTOR, 10000);
    bnoWrist.enableReport(SH2_GYROSCOPE_CALIBRATED, 10000);
  }
  while (bnoWrist.getSensorEvent(&sv)) {
    anyNew = true;
    if (sv.sensorId == SH2_ROTATION_VECTOR) {
      lastQWrist = {sv.un.rotationVector.real, sv.un.rotationVector.i, sv.un.rotationVector.j, sv.un.rotationVector.k};
    } else if (sv.sensorId == SH2_GYROSCOPE_CALIBRATED) {
      float gx = sv.un.gyroscope.x, gy = sv.un.gyroscope.y, gz = sv.un.gyroscope.z;
      lastOmegaWrist = sqrtf(gx*gx + gy*gy + gz*gz);
    }
  }

  qBase = lastQBase; qWrist = lastQWrist; G_load = lastGLoad; omegaRaw = lastOmegaWrist;
  return anyNew;
#endif
}

void setup() {
  Serial.begin(230400);
#if !TEST_OMEGA_SIM
  Wire.begin(21, 22);
  Wire.setClock(400000);
  bnoBase.begin_I2C(0x4A, &Wire);
  bnoWrist.begin_I2C(0x4B, &Wire);
  bnoBase.enableReport(SH2_ROTATION_VECTOR, 10000);
  bnoBase.enableReport(SH2_ACCELEROMETER, 10000);
  bnoWrist.enableReport(SH2_ROTATION_VECTOR, 10000);
  bnoWrist.enableReport(SH2_GYROSCOPE_CALIBRATED, 10000);
#endif
  notchOmega.init(10.0f, 5.0f, 100.0f);
  bootMs = millis();
  lastImuMs = bootMs;
}

void loop() {
  uint32_t now = millis();
  if (now - lastLoopMs < 10) return;
  lastLoopMs = now;

  Quat qb, qw; float G = 1.0f, omegaRaw = 0.0f;
  if (read_imu(qb, qw, G, omegaRaw)) lastImuMs = now;
  bool imuOk = (now - lastImuMs) <= IMU_TIMEOUT_MS;

  float omegaFilt = notchOmega.step(omegaRaw);
  float alphaAng = (omegaFilt - prevOmegaFilt) / DT;
  float jerk = fabsf(alphaAng - prevAlpha) / DT;
  prevOmegaFilt = omegaFilt; prevAlpha = alphaAng;
  if (now - bootMs < 1000) jerk = 0.0f;

  Vec3 uHand = get_rel_hand_vec(qb, qw);
  float gTerm = max(0.0f, G - 2.5f);
  float aRaw = imuOk ? expf(-0.25f * gTerm * gTerm - 1e-4f * jerk * jerk) : 0.0f;
  alphaCur = constrain(alphaCur + constrain(aRaw - alphaCur, -2.0f * DT, 2.0f * DT), 0.0f, 1.0f);

  if (!imuOk) {
    state = HOLD; alphaCur = 0.0f; recoverTimer = 0.0f;
  } else if (state == HOLD) {
    bool inWin = (G < 2.0f) && (omegaFilt > 0.087f) && (omegaFilt < 0.785f);
    recoverTimer = inWin ? (recoverTimer + DT) : 0.0f;
    if (recoverTimer >= 0.30f && aRaw > 0.25f) state = ASSIST;
    else alphaCur = 0.0f;
  } else {
    if (aRaw < 0.25f) { state = HOLD; alphaCur = 0.0f; recoverTimer = 0.0f; }
    else if (alphaCur <= 0.75f) state = ASSIST;
    else {
      state = PILOT;
      if (acosf(constrain(uHand.z, -1.0f, 1.0f)) <= radians(DELTA_MAX_DEG)) lastSafe = uHand;
    }
  }

  Vec3 vCmd = { alphaCur*uHand.x + (1.0f-alphaCur)*lastSafe.x, alphaCur*uHand.y + (1.0f-alphaCur)*lastSafe.y, alphaCur*uHand.z + (1.0f-alphaCur)*lastSafe.z };
  float vn = sqrtf(vCmd.x*vCmd.x + vCmd.y*vCmd.y + vCmd.z*vCmd.z);
  if (vn > 1e-6f) { vCmd.x /= vn; vCmd.y /= vn; vCmd.z /= vn; }

  float delta = DELTA_MAX_DEG * tanhf(acosf(constrain(vCmd.z, -1.0f, 1.0f)) / radians(10.0f));
  float psi = atan2f(vCmd.y, vCmd.x);
  float budget = AUTH_FRAC * MDOT_TOTAL, mBase = (0.5f * budget) / 6.0f, dM = (0.5f * budget) * (delta / DELTA_MAX_DEG);

  float w[6], sw = 0.0f;
  for (int i = 0; i < 6; i++) { w[i] = max(0.0f, cosf(psi - 2.0f * PI * i / 6.0f)); sw += w[i]; }
  if (sw < 1e-6f) { w[((int)roundf(psi / (PI / 3.0f)) % 6 + 6) % 6] = 1.0f; sw = 1.0f; }

  const char* stStr = (state == PILOT) ? "PILOT" : (state == ASSIST ? "ASSIST" : "HOLD");
  Serial.printf("%s,%.3f,%.2f,%.1f", stStr, alphaCur, delta, degrees(psi));
  for (int i = 0; i < 6; i++) Serial.printf(",%.5f", mBase + dM * w[i] / sw);
  Serial.println();
}
