#include <Arduino.h>
#include <SPI.h>
#include <math.h>

// ============================================================================
// 项目 A (Tactile-ProjA-01): 多模态仿生指尖主动材质识别 —— 完整采数与主动探测固件
// 主控: ESP32-S3-DevKitC-1 (N16R8) | 串口波特率: 115200
// ============================================================================

// --- 1. X / Z 步进滑台 (TMC2209, T6x4 导程 4mm, 16 细分 => 800 step/mm) ---
static const int PIN_X_STEP   = 15;
static const int PIN_X_DIR    = 16;
static const int PIN_X_EN     = 17;  // 低电平使能
static const int PIN_X_LIMIT  = 41;  // 水平 X 轴左端限位，INPUT_PULLUP (触发=LOW)

static const int PIN_Z_STEP   = 4;
static const int PIN_Z_DIR    = 5;
static const int PIN_Z_EN     = 6;   // 低电平使能
static const int PIN_Z_LIMIT  = 42;  // 垂直 Z 轴顶部限位，INPUT_PULLUP (触发=LOW)

static const float STEPS_PER_MM  = 3200.0f; // 实机校准：T6x4 + TMC2209 64细分 => 3200 step/mm (真实物理毫米 1:1)
static const bool  X_DIR_INVERT  = false;   // +mm = 右移, -mm = 左移(朝左限位)
static const bool  Z_DIR_INVERT  = true;    // +mm = 上移(朝顶限位), -mm = 下压(朝称盘)
static const float Z_OVERLOAD_G  = 800.0f;  // 1kg 称重台安全上限（下压超 800g 自动急停）
static float       xSoftMaxMm    = 85.0f;   // X 轴右端软限位（真实 85 mm，防撞 100mm 导轨右框）
static const float SPEED_X_FAST  = 14.0f;   // 真实 14 mm/s（平滑梯形加减速）
static const float SPEED_Z_FAST  = 12.0f;   // 真实 12 mm/s（平滑梯形加减速）

// --- 2. 动作①：法向测力底座 (HX711 24-bit ADC) ---
static const int PIN_HX_DT    = 8;
static const int PIN_HX_SCK   = 9;

// --- 3. 动作②：PI 加热膜 PWM + 薄膜 MF55 10K B3950 NTC ---
static const int PIN_HEAT_PWM = 40;  // D4184 高电平导通
static const int PIN_NTC_TIP  = 1;   // ADC1_CH0: 指尖接触面薄膜 NTC
static const int PIN_NTC_ENV  = 2;   // ADC1_CH1: 可选室温参考 NTC

// --- 4. 动作③：GY-291 ADXL345 三轴加速度计 (4 线高速 SPI2) ---
static const int PIN_SPI_CS   = 10;
static const int PIN_SPI_MOSI = 11;  // 接 ADXL345 SDA
static const int PIN_SPI_SCLK = 12;  // 接 ADXL345 SCL
static const int PIN_SPI_MISO = 13;  // 接 ADXL345 SDO

// ===================== HX711 原生驱动 =====================
static bool     hxPresent = false;
static int32_t  hxZeroOffset = 0;
static float    hxScaleCountsPerGram = 430.0f;
static int32_t  hxLastRaw = 0;
static float    hxLastGrams = 0.0f;

static bool hxReadRaw(int32_t &outVal, uint32_t timeoutMs = 150) {
  uint32_t t0 = millis();
  while (digitalRead(PIN_HX_DT) == HIGH) {
    if (millis() - t0 > timeoutMs) return false;
    delayMicroseconds(150);
  }
  uint32_t raw = 0;
  noInterrupts();
  for (int i = 0; i < 24; i++) {
    digitalWrite(PIN_HX_SCK, HIGH);
    delayMicroseconds(2);
    raw = (raw << 1) | (digitalRead(PIN_HX_DT) ? 1UL : 0UL);
    digitalWrite(PIN_HX_SCK, LOW);
    delayMicroseconds(2);
  }
  digitalWrite(PIN_HX_SCK, HIGH);
  delayMicroseconds(2);
  digitalWrite(PIN_HX_SCK, LOW);
  delayMicroseconds(2);
  interrupts();

  if (raw & 0x800000UL) raw |= 0xFF000000UL;
  int32_t val = (int32_t)raw;
  if (val == -1 || val == 0 || val == 8388607 || val == -8388608) {
    outVal = val;
    return false;
  }
  outVal = val;
  return true;
}

static bool hxPollNonBlocking() {
  if (!hxPresent || digitalRead(PIN_HX_DT) != LOW) return false;
  int32_t raw = 0;
  if (hxReadRaw(raw, 2)) {
    hxLastRaw = raw;
    hxLastGrams = (float)(raw - hxZeroOffset) / hxScaleCountsPerGram;
    return true;
  }
  return false;
}

static bool hxReadAverage(int32_t &outAvg, int samples = 8) {
  int64_t sum = 0;
  int ok = 0;
  for (int i = 0; i < samples; i++) {
    int32_t v = 0;
    if (hxReadRaw(v, 150)) {
      sum += v;
      ok++;
    }
    delay(2);
  }
  if (ok == 0) return false;
  outAvg = (int32_t)(sum / ok);
  return true;
}

static void hxTare() {
  int32_t avg = 0;
  if (hxReadAverage(avg, 10)) {
    hxZeroOffset = avg;
    hxLastRaw = avg;
    hxLastGrams = 0.0f;
    hxPresent = true;
    Serial.printf("[HX711] Tare OK: zero_offset=%ld\n", (long)hxZeroOffset);
  } else {
    hxPresent = false;
    Serial.println("[HX711] Tare FAILED");
  }
}

// ===================== ADXL345 原生 4 线 SPI 驱动 =====================
static SPIClass adxlSpi(FSPI);
static bool     adxlPresent = false;
static uint8_t  adxlDevId = 0;
static float    adxlX = 0.0f, adxlY = 0.0f, adxlZ = 0.0f;

static uint8_t adxlReadReg(uint8_t reg) {
  adxlSpi.beginTransaction(SPISettings(4000000, MSBFIRST, SPI_MODE3));
  digitalWrite(PIN_SPI_CS, LOW);
  adxlSpi.transfer(0x80 | (reg & 0x3F));
  uint8_t val = adxlSpi.transfer(0x00);
  digitalWrite(PIN_SPI_CS, HIGH);
  adxlSpi.endTransaction();
  return val;
}

static void adxlWriteReg(uint8_t reg, uint8_t val) {
  adxlSpi.beginTransaction(SPISettings(4000000, MSBFIRST, SPI_MODE3));
  digitalWrite(PIN_SPI_CS, LOW);
  adxlSpi.transfer(reg & 0x3F);
  adxlSpi.transfer(val);
  digitalWrite(PIN_SPI_CS, HIGH);
  adxlSpi.endTransaction();
}

static bool adxlReadXYZ(float &gx, float &gy, float &gz) {
  if (!adxlPresent) return false;
  uint8_t buf[6];
  adxlSpi.beginTransaction(SPISettings(4000000, MSBFIRST, SPI_MODE3));
  digitalWrite(PIN_SPI_CS, LOW);
  adxlSpi.transfer(0xC0 | 0x32);
  for (int i = 0; i < 6; i++) buf[i] = adxlSpi.transfer(0x00);
  digitalWrite(PIN_SPI_CS, HIGH);
  adxlSpi.endTransaction();

  int16_t rx = (int16_t)((buf[1] << 8) | buf[0]);
  int16_t ry = (int16_t)((buf[3] << 8) | buf[2]);
  int16_t rz = (int16_t)((buf[5] << 8) | buf[4]);
  gx = rx * 0.00390625f;
  gy = ry * 0.00390625f;
  gz = rz * 0.00390625f;
  return true;
}

static bool initAdxl345() {
  pinMode(PIN_SPI_CS, OUTPUT);
  digitalWrite(PIN_SPI_CS, HIGH);
  adxlSpi.begin(PIN_SPI_SCLK, PIN_SPI_MISO, PIN_SPI_MOSI, PIN_SPI_CS);
  delay(10);
  adxlDevId = adxlReadReg(0x00);
  if (adxlDevId != 0xE5) {
    adxlPresent = false;
    return false;
  }
  adxlWriteReg(0x31, 0x0B); // FULL_RES, +/-16g
  adxlWriteReg(0x2C, 0x0F); // 3200 Hz
  adxlWriteReg(0x2D, 0x08); // Measure mode
  delay(10);
  adxlPresent = true;
  return true;
}

// ===================== MF55 薄膜 NTC 测温 (10kΩ 分压 + B=3950) =====================
struct NtcReading {
  bool  valid = false;
  float mv = 0.0f;
  float rOhm = 0.0f;
  float tempC = NAN;
};

static NtcReading readNtc(int pin) {
  NtcReading r;
  uint32_t sumMv = 0;
  const int N = 16;
  for (int i = 0; i < N; i++) {
    sumMv += analogReadMilliVolts(pin);
    delayMicroseconds(150);
  }
  r.mv = (float)sumMv / (float)N;
  if (r.mv < 150.0f || r.mv > 3150.0f) {
    r.valid = false;
    return r;
  }
  const float vccMv = 3300.0f;
  const float rPullup = 10000.0f;
  r.rOhm = rPullup * r.mv / (vccMv - r.mv);
  float invT = (1.0f / 298.15f) + (logf(r.rOhm / 10000.0f) / 3950.0f);
  r.tempC = (1.0f / invT) - 273.15f;
  r.valid = (r.tempC > -20.0f && r.tempC < 120.0f);
  return r;
}

// ===================== 加热 PWM & 双轴步进控制 =====================
static uint8_t  heatDutyPct = 0;
static float    posXmm = 0.0f;
static float    posZmm = 0.0f;
static bool     xHomed = false;
static bool     zHomed = false;
static bool     autoReport = true;
static uint32_t lastReportMs = 0;
static String   cmdBuf = "";

static void setHeatPct(uint8_t pct) {
  if (pct > 100) pct = 100;
  heatDutyPct = pct;
  uint32_t duty = (uint32_t)pct * 255UL / 100UL;
  ledcWrite(PIN_HEAT_PWM, duty);
}

static void disableMotors() {
  digitalWrite(PIN_X_EN, HIGH);
  digitalWrite(PIN_Z_EN, HIGH);
}

static bool checkSerialAbort() {
  if (Serial.available()) {
    int c = Serial.peek();
    if (c == '!' || c == 'S') return true;
  }
  return false;
}

// 带梯形加减速的步进运动（速度快、不丢步、带限位 + X右软限位 + Z下压800g过载保护）
static float moveAxisMm(char axis, float deltaMm, float speedMmS = -1.0f, bool ignoreSoftLimit = false) {
  int stepPin  = (axis == 'X') ? PIN_X_STEP  : PIN_Z_STEP;
  int dirPin   = (axis == 'X') ? PIN_X_DIR   : PIN_Z_DIR;
  int enPin    = (axis == 'X') ? PIN_X_EN    : PIN_Z_EN;
  int limitPin = (axis == 'X') ? PIN_X_LIMIT : PIN_Z_LIMIT;
  bool invert  = (axis == 'X') ? X_DIR_INVERT : Z_DIR_INVERT;

  if (speedMmS <= 0.0f) speedMmS = (axis == 'X') ? SPEED_X_FAST : SPEED_Z_FAST;
  if (speedMmS < 0.5f)  speedMmS = 0.5f;
  if (speedMmS > 18.0f) speedMmS = 18.0f;

  // X 轴右侧软限位保护（因为 X 轴只有左限位开关，右边没有！）
  if (axis == 'X' && !ignoreSoftLimit) {
    if (xHomed) {
      float targetX = posXmm + deltaMm;
      if (targetX > xSoftMaxMm) {
        deltaMm = xSoftMaxMm - posXmm;
        Serial.printf("[SAFE:X_RIGHT] Clamped to soft max %.1fmm\n", xSoftMaxMm);
      }
    } else if (deltaMm > 60.0f) {
      deltaMm = 60.0f;
      Serial.println("[SAFE:X_UNHOMED] Single +X move capped at 60mm (home first)");
    }
  }

  if (fabsf(deltaMm) < 0.01f) return 0.0f;

  if (axis == 'Z' && deltaMm < 0.0f && hxPresent && fabsf(hxLastGrams) >= Z_OVERLOAD_G) {
    Serial.printf("[SAFE:OVERLOAD] Z downward blocked (mass=%.1fg >= %.0fg)\n", hxLastGrams, Z_OVERLOAD_G);
    return 0.0f;
  }

  bool logicalPos = (deltaMm >= 0.0f);
  bool dirHigh = logicalPos ^ invert;
  long totalSteps = (long)lroundf(fabsf(deltaMm) * STEPS_PER_MM);

  float minHalfUs = 500000.0f / (speedMmS * STEPS_PER_MM);
  if (minHalfUs < 9.0f) minHalfUs = 9.0f;
  float startHalfUs = max(minHalfUs, 500000.0f / (3.0f * STEPS_PER_MM)); // 起步 3 mm/s
  long rampSteps = min(totalSteps / 3, 2400L); // 约 0.75mm 平滑加减速防丢步

  digitalWrite(enPin, LOW);
  delay(2);
  digitalWrite(dirPin, dirHigh ? HIGH : LOW);
  delayMicroseconds(20);

  long moved = 0;
  bool hitLimit = false;
  bool hitOverload = false;
  for (long i = 0; i < totalSteps; i++) {
    bool movingToLimit = (axis == 'X') ? (!logicalPos) : logicalPos;
    if (movingToLimit && digitalRead(limitPin) == LOW) {
      hitLimit = true;
      break;
    }
    if (axis == 'Z' && !logicalPos && (i & 0x3F) == 0 && hxPollNonBlocking()) {
      if (fabsf(hxLastGrams) >= Z_OVERLOAD_G) {
        hitOverload = true;
        break;
      }
    }
    // 简单平滑梯形加减速
    float halfUs = minHalfUs;
    if (rampSteps > 0) {
      if (i < rampSteps) {
        float frac = (float)i / (float)rampSteps;
        halfUs = startHalfUs - (startHalfUs - minHalfUs) * frac;
      } else if (totalSteps - 1 - i < rampSteps) {
        float frac = (float)(totalSteps - 1 - i) / (float)rampSteps;
        halfUs = startHalfUs - (startHalfUs - minHalfUs) * frac;
      }
    }
    uint32_t dUs = (uint32_t)halfUs;
    digitalWrite(stepPin, HIGH);
    delayMicroseconds(dUs);
    digitalWrite(stepPin, LOW);
    delayMicroseconds(dUs);
    moved++;
    if ((i & 0xFF) == 0) yield();
  }

  float actualMm = (logicalPos ? 1.0f : -1.0f) * ((float)moved / STEPS_PER_MM);
  if (axis == 'X') {
    posXmm += actualMm;
    if (hitLimit) { posXmm = 0.0f; xHomed = true; }
  } else {
    posZmm += actualMm;
    if (hitLimit) { posZmm = 0.0f; zHomed = true; }
  }

  Serial.printf("[MOVE:%c] req=%.2fmm actual=%.2fmm pos=%.2fmm limit=%d overload=%d\n",
                axis, deltaMm, actualMm, (axis == 'X') ? posXmm : posZmm,
                hitLimit ? 1 : 0, hitOverload ? 1 : 0);
  return actualMm;
}

static void homeAxis(char axis) {
  Serial.printf("[HOME:%c] Starting...\n", axis);
  if (axis == 'Z') {
    moveAxisMm('Z', +115.0f, SPEED_Z_FAST, true);
    if (digitalRead(PIN_Z_LIMIT) == LOW) {
      moveAxisMm('Z', -2.0f, 6.0f, true);
      moveAxisMm('Z', +4.0f, 2.5f, true);
      moveAxisMm('Z', -1.5f, 6.0f, true);
      posZmm = 0.0f;
      zHomed = true;
      Serial.println("[HOME:Z] OK (posZ=0.00mm at top)");
    } else {
      Serial.println("[HOME:Z] WARN: top limit not triggered");
    }
  } else {
    moveAxisMm('X', -115.0f, SPEED_X_FAST, true);
    if (digitalRead(PIN_X_LIMIT) == LOW) {
      moveAxisMm('X', +2.0f, 6.0f, true);
      moveAxisMm('X', -4.0f, 2.5f, true);
      moveAxisMm('X', +1.5f, 6.0f, true);
      posXmm = 0.0f;
      xHomed = true;
      Serial.printf("[HOME:X] OK (posX=0.00mm at left, soft_max=%.1fmm)\n", xSoftMaxMm);
    } else {
      Serial.println("[HOME:X] WARN: left limit not triggered");
    }
  }
}

// ===================== 一键三模态主动触觉探测 =====================
// 用法: CMD:PROBE:<target_g>:<hold_ms>:<slide_mm>  例: CMD:PROBE:250:2000:10
static void runTactileProbe(float targetG, uint32_t holdMs, float slideMm) {
  if (targetG < 60.0f)  targetG = 60.0f;
  if (targetG > 600.0f) targetG = 600.0f;
  if (holdMs < 500)     holdMs = 500;
  if (holdMs > 5000)    holdMs = 5000;
  if (slideMm < 0.0f)   slideMm = 0.0f;
  if (slideMm > 20.0f)  slideMm = 20.0f;

  Serial.printf("PROBE_START | targetG=%.0f holdMs=%lu slideMm=%.1f posX=%.2f posZ=%.2f\n",
                targetG, (unsigned long)holdMs, slideMm, posXmm, posZmm);

  // 0. 轻载状态下先去皮（滤除试样自重），记录接触前初温 T0
  if (hxPresent && fabsf(hxLastGrams) < 80.0f) {
    hxTare();
  }
  NtcReading tInit = readNtc(PIN_NTC_TIP);
  float t0 = tInit.valid ? tInit.tempC : NAN;

  // 1. 阶段①：快速下压寻找接触面 (真实 10 mm/s，最大行程 105 mm，触碰 >= 20g 即停)
  digitalWrite(PIN_Z_EN, LOW);
  delay(2);
  bool zDownDir = (false ^ Z_DIR_INVERT);
  digitalWrite(PIN_Z_DIR, zDownDir ? HIGH : LOW);
  delayMicroseconds(20);

  long approachSteps = (long)(105.0f * STEPS_PER_MM);
  uint32_t appHalfUs = (uint32_t)(500000.0f / (10.0f * STEPS_PER_MM));
  bool contacted = false;
  long appMoved = 0;
  for (long i = 0; i < approachSteps; i++) {
    if ((i & 0xFF) == 0 && hxPollNonBlocking()) {
      if (hxLastGrams >= 20.0f) {
        contacted = true;
        break;
      }
    }
    digitalWrite(PIN_Z_STEP, HIGH);
    delayMicroseconds(appHalfUs);
    digitalWrite(PIN_Z_STEP, LOW);
    delayMicroseconds(appHalfUs);
    appMoved++;
    if ((i & 0x3FF) == 0) yield();
  }
  posZmm -= (float)appMoved / STEPS_PER_MM;

  // 无论是否检测到接触，立刻切断加热 PWM 防过热！
  setHeatPct(0);

  if (!contacted) {
    Serial.println("PROBE_ERR | No sample contact within 105mm");
    moveAxisMm('Z', +20.0f, SPEED_Z_FAST, true);
    disableMotors();
    return;
  }

  // 3. 阶段②：慢速精准加压至 targetG (真实 1.5 mm/s)，采集力-位移计算等效刚度 K_eq
  float zAtF1 = NAN, f1N = NAN;
  float zAtF2 = NAN, f2N = NAN;
  float maxG = hxLastGrams;
  long pressSteps = (long)(10.0f * STEPS_PER_MM);
  uint32_t pressHalfUs = (uint32_t)(500000.0f / (1.5f * STEPS_PER_MM));
  long pressMoved = 0;

  for (long i = 0; i < pressSteps; i++) {
    if ((i & 0x7F) == 0 && hxPollNonBlocking()) {
      float dzNow = (float)pressMoved / STEPS_PER_MM;
      float fNowN = hxLastGrams * 0.00980665f;
      if (hxLastGrams > maxG) maxG = hxLastGrams;
      Serial.printf("PROBE_FORCE | dz=%.3f mass=%.1f fz=%.3f\n", dzNow, hxLastGrams, fNowN);
      if (isnan(zAtF1) && hxLastGrams >= 60.0f) {
        zAtF1 = dzNow;
        f1N = fNowN;
      }
      if (hxLastGrams >= targetG || hxLastGrams >= Z_OVERLOAD_G) {
        zAtF2 = dzNow;
        f2N = fNowN;
        break;
      }
    }
    digitalWrite(PIN_Z_STEP, HIGH);
    delayMicroseconds(pressHalfUs);
    digitalWrite(PIN_Z_STEP, LOW);
    delayMicroseconds(pressHalfUs);
    pressMoved++;
    if ((i & 0x3FF) == 0) yield();
  }
  float dzTotal = (float)pressMoved / STEPS_PER_MM;
  posZmm -= dzTotal;
  if (isnan(zAtF2)) { zAtF2 = dzTotal; f2N = maxG * 0.00980665f; }
  float kEq = 0.0f;
  if (!isnan(zAtF1) && (zAtF2 - zAtF1) > 0.03f) {
    kEq = (f2N - f1N) / (zAtF2 - zAtF1);
  } else if (dzTotal > 0.03f) {
    kEq = (maxG * 0.00980665f) / dzTotal;
  }

  // 4. 阶段③：停一下（保持按压 holdMs，每 100ms 采一次指尖温降曲线）
  uint32_t tHoldStart = millis();
  float tHold0 = NAN, tHold05 = NAN, tHoldEnd = NAN;
  uint32_t nextSampleMs = 0;
  while (true) {
    uint32_t elapsed = millis() - tHoldStart;
    if (elapsed >= nextSampleMs) {
      hxPollNonBlocking();
      NtcReading tr = readNtc(PIN_NTC_TIP);
      float tc = tr.valid ? tr.tempC : NAN;
      if (isnan(tHold0)) tHold0 = tc;
      if (isnan(tHold05) && elapsed >= 500) tHold05 = tc;
      tHoldEnd = tc;
      Serial.printf("PROBE_THERM | ms=%lu tip=%.2f mass=%.1f\n",
                    (unsigned long)elapsed, tc, hxLastGrams);
      nextSampleMs += 100;
    }
    if (elapsed >= holdMs) break;
    delay(5);
  }
  if (isnan(t0)) t0 = tHold0;
  float dT2s = (!isnan(tHold0) && !isnan(tHoldEnd)) ? (tHold0 - tHoldEnd) : 0.0f;
  float slope05 = (!isnan(tHold0) && !isnan(tHold05)) ? ((tHold0 - tHold05) / 0.5f) : 0.0f;

  // 5. 阶段④：按需短滑测摩擦振动纹理 (X 轴平滑短滑，绝不越界)
  float vibRms = 0.0f;
  float vibHfRatio = 0.0f;
  uint32_t vibSamples = 0;
  float actualSlide = 0.0f;

  if (slideMm >= 2.0f) {
    // 如果右侧余量不足则改为向左滑（避开右端无限位风险）
    float slideDirSign = +1.0f;
    if (xHomed && (posXmm + slideMm > xSoftMaxMm)) {
      slideDirSign = -1.0f;
    } else if (digitalRead(PIN_X_LIMIT) == LOW) {
      slideDirSign = +1.0f;
    }
    bool slidePos = (slideDirSign > 0.0f);
    bool xDirHigh = slidePos ^ X_DIR_INVERT;

    digitalWrite(PIN_X_EN, LOW);
    delay(2);
    digitalWrite(PIN_X_DIR, xDirHigh ? HIGH : LOW);
    delayMicroseconds(20);

    long slideSteps = (long)lroundf(slideMm * STEPS_PER_MM);
    uint32_t slideHalfUs = (uint32_t)(500000.0f / (8.0f * STEPS_PER_MM)); // 真实 8 mm/s 匀速滑动
    double sumSq = 0.0;
    double sumDiffSq = 0.0;
    float mx = 0, my = 0, mz = 0;
    float px = 0, py = 0, pz = 0;
    long movedX = 0;

    for (long i = 0; i < slideSteps; i++) {
      if (!slidePos && digitalRead(PIN_X_LIMIT) == LOW) break;
      digitalWrite(PIN_X_STEP, HIGH);
      delayMicroseconds(slideHalfUs);
      digitalWrite(PIN_X_STEP, LOW);
      delayMicroseconds(slideHalfUs);
      movedX++;

      // 每 24 步 (~0.94 ms => ~1066 Hz) 采一次 ADXL345
      if (adxlPresent && (i % 24 == 0)) {
        float x, y, z;
        adxlReadXYZ(x, y, z);
        if (vibSamples == 0) {
          mx = x; my = y; mz = z;
          px = x; py = y; pz = z;
        }
        mx = mx * 0.97f + x * 0.03f;
        my = my * 0.97f + y * 0.03f;
        mz = mz * 0.97f + z * 0.03f;
        float dx = x - mx, dy = y - my, dz = z - mz;
        sumSq += (double)(dx*dx + dy*dy + dz*dz);
        float ddx = x - px, ddy = y - py, ddz = z - pz;
        sumDiffSq += (double)(ddx*ddx + ddy*ddy + ddz*ddz);
        px = x; py = y; pz = z;
        vibSamples++;
      }
      if ((i & 0xFF) == 0) yield();
    }
    actualSlide = slideDirSign * ((float)movedX / STEPS_PER_MM);
    posXmm += actualSlide;
    if (vibSamples > 10) {
      vibRms = sqrtf((float)(sumSq / (double)vibSamples));
      float diffRms = sqrtf((float)(sumDiffSq / (double)vibSamples));
      vibHfRatio = (vibRms > 1e-4f) ? (diffRms / vibRms) : 0.0f;
    }
  }

  // 6. 阶段⑤：快速抬起 Z 轴脱离试样 (+18mm)，再把 X 轴回正到探测起点
  moveAxisMm('Z', +18.0f, SPEED_Z_FAST, true);
  if (fabsf(actualSlide) > 0.1f) {
    moveAxisMm('X', -actualSlide, SPEED_X_FAST, true);
  }
  disableMotors();

  Serial.printf("PROBE_DONE | T0=%.2f T2s=%.2f dT2s=%.2f slope=%.2f | Keq=%.2f maxG=%.1f dz=%.2f | vibRMS=%.4f vibHF=%.3f samples=%lu\n",
                tHold0, tHoldEnd, dT2s, slope05, kEq, maxG, dzTotal, vibRms, vibHfRatio, (unsigned long)vibSamples);
}

// ===================== 串口状态输出与交互命令 =====================
static void printStatusLine() {
  int32_t raw = 0;
  if (hxReadRaw(raw, 40)) {
    hxPresent = true;
    hxLastRaw = raw;
    hxLastGrams = (float)(raw - hxZeroOffset) / hxScaleCountsPerGram;
  }
  float fzN = hxLastGrams * 0.00980665f;

  adxlReadXYZ(adxlX, adxlY, adxlZ);
  NtcReading ntcTip = readNtc(PIN_NTC_TIP);
  NtcReading ntcEnv = readNtc(PIN_NTC_ENV);

  int limX = (digitalRead(PIN_X_LIMIT) == LOW) ? 1 : 0;
  int limZ = (digitalRead(PIN_Z_LIMIT) == LOW) ? 1 : 0;

  Serial.printf("STAT | HX711:%s raw=%ld mass=%.1fg (Fz=%.3fN) | ",
                hxPresent ? "OK" : "NC", (long)hxLastRaw, hxLastGrams, fzN);
  Serial.printf("ADXL:%s(0x%02X) xyz=[%+.3f,%+.3f,%+.3f]g | ",
                adxlPresent ? "OK" : "NC", adxlDevId, adxlX, adxlY, adxlZ);
  if (ntcTip.valid) Serial.printf("T_tip=%.2fC ", ntcTip.tempC);
  else              Serial.printf("T_tip=NC(%.0fmV) ", ntcTip.mv);
  if (ntcEnv.valid) Serial.printf("T_env=%.2fC | ", ntcEnv.tempC);
  else              Serial.printf("T_env=NC(%.0fmV) | ", ntcEnv.mv);
  Serial.printf("LIM[X=%d,Z=%d] HEAT=%u%% POS[X=%.2f,Z=%.2f]\n",
                limX, limZ, (unsigned)heatDutyPct, posXmm, posZmm);
}

static void handleCommand(String line) {
  line.trim();
  if (line.length() == 0) return;

  if (line == "CMD:HELP") {
    Serial.println("Commands: CMD:STATUS | CMD:TARE | CMD:CAL:<g> | CMD:ADXL:BURST:<ms>");
    Serial.println("          CMD:MOVE:X:<mm> | CMD:MOVE:Z:<mm> | CMD:HOME:X | CMD:HOME:Z | CMD:HOME:ALL");
    Serial.println("          CMD:PROBE:<target_g>:<hold_ms>:<slide_mm> | CMD:HEAT:<0-100> | CMD:STOP");
  } else if (line == "CMD:STATUS") {
    printStatusLine();
  } else if (line == "CMD:TARE") {
    hxTare();
  } else if (line.startsWith("CMD:CAL:")) {
    float knownG = line.substring(8).toFloat();
    int32_t avg = 0;
    if (knownG > 1.0f && hxReadAverage(avg, 12)) {
      float diff = (float)(avg - hxZeroOffset);
      if (fabsf(diff) > 100.0f) {
        hxScaleCountsPerGram = diff / knownG;
        Serial.printf("[HX711] Calibrated with %.1fg -> scale=%.3f counts/g\n", knownG, hxScaleCountsPerGram);
      } else {
        Serial.println("[HX711] Cal failed: delta too small");
      }
    }
  } else if (line == "CMD:ADXL:SCAN") {
    bool ok = initAdxl345();
    Serial.printf("[ADXL345] SPI Rescan DEVID=0x%02X -> %s\n", adxlDevId, ok ? "OK" : "NOT FOUND");
  } else if (line.startsWith("CMD:ADXL:BURST:")) {
    uint32_t durMs = (uint32_t)line.substring(15).toInt();
    if (durMs < 50) durMs = 50;
    if (durMs > 3000) durMs = 3000;
    if (!adxlPresent) { Serial.println("[ADXL345] Not detected"); return; }
    uint32_t t0 = millis(), cnt = 0;
    double sumSq = 0.0;
    float mx = 0, my = 0, mz = 0;
    while (millis() - t0 < durMs) {
      float x, y, z;
      adxlReadXYZ(x, y, z);
      if (cnt == 0) { mx = x; my = y; mz = z; }
      mx = mx * 0.98f + x * 0.02f;
      my = my * 0.98f + y * 0.02f;
      mz = mz * 0.98f + z * 0.02f;
      float dx = x - mx, dy = y - my, dz = z - mz;
      sumSq += (double)(dx*dx + dy*dy + dz*dz);
      cnt++;
      delayMicroseconds(400);
    }
    float rms = (cnt > 0) ? sqrtf((float)(sumSq / cnt)) : 0.0f;
    Serial.printf("[ADXL345] Burst %lums samples=%lu (~%.0f Hz) dynamic_RMS=%.4fg\n",
                  (unsigned long)durMs, (unsigned long)cnt,
                  (cnt * 1000.0f) / (float)durMs, rms);
  } else if (line.startsWith("CMD:MOVE:X:")) {
    moveAxisMm('X', line.substring(11).toFloat(), SPEED_X_FAST, false);
  } else if (line.startsWith("CMD:MOVE:Z:")) {
    moveAxisMm('Z', line.substring(11).toFloat(), SPEED_Z_FAST, false);
  } else if (line.startsWith("CMD:GOTO:X:")) {
    float targetX = line.substring(11).toFloat();
    if (!xHomed) {
      homeAxis('Z');
      homeAxis('X');
    }
    moveAxisMm('X', targetX - posXmm, SPEED_X_FAST, false);
  } else if (line.startsWith("CMD:SET_XMAX:")) {
    float xm = line.substring(13).toFloat();
    if (xm >= 20.0f && xm <= 400.0f) {
      xSoftMaxMm = xm;
      Serial.printf("[CFG] xSoftMaxMm=%.1fmm\n", xSoftMaxMm);
    }
  } else if (line == "CMD:HOME:Z") {
    homeAxis('Z');
  } else if (line == "CMD:HOME:X") {
    homeAxis('X');
  } else if (line == "CMD:HOME:ALL") {
    homeAxis('Z'); // 务必先抬高 Z 再回 X，防撞试样！
    homeAxis('X');
    disableMotors();
  } else if (line.startsWith("CMD:PROBE:")) {
    // 格式: CMD:PROBE:<target_g>:<hold_ms>:<slide_mm>
    String args = line.substring(10);
    int c1 = args.indexOf(':');
    int c2 = (c1 >= 0) ? args.indexOf(':', c1 + 1) : -1;
    float tg = (c1 >= 0) ? args.substring(0, c1).toFloat() : args.toFloat();
    uint32_t hm = (c1 >= 0 && c2 >= 0) ? (uint32_t)args.substring(c1 + 1, c2).toInt() : 2000;
    float sm = (c2 >= 0) ? args.substring(c2 + 1).toFloat() : 10.0f;
    runTactileProbe(tg, hm, sm);
  } else if (line == "CMD:MOTOR:OFF" || line == "CMD:STOP") {
    disableMotors();
    setHeatPct(0);
    Serial.println("[SAFE] Motors DISABLED, Heater OFF");
  } else if (line.startsWith("CMD:HEAT:")) {
    int pct = line.substring(9).toInt();
    setHeatPct((uint8_t)constrain(pct, 0, 100));
    Serial.printf("[HEAT] PWM duty set to %d%%\n", (int)heatDutyPct);
  } else if (line.startsWith("CMD:AUTO:")) {
    autoReport = (line.substring(9).toInt() != 0);
    Serial.printf("[AUTO] periodic report = %d\n", autoReport ? 1 : 0);
  } else {
    Serial.printf("[ERR] Unknown cmd: %s\n", line.c_str());
  }
}

void setup() {
  Serial.begin(115200);
  delay(400);
  Serial.println("\n=== Tactile-ProjA-01 (Multi-modal Bionic Fingertip V2) Boot ===");

  pinMode(PIN_X_STEP, OUTPUT); digitalWrite(PIN_X_STEP, LOW);
  pinMode(PIN_X_DIR,  OUTPUT); digitalWrite(PIN_X_DIR,  LOW);
  pinMode(PIN_X_EN,   OUTPUT); digitalWrite(PIN_X_EN,   HIGH);
  pinMode(PIN_X_LIMIT, INPUT_PULLUP);

  pinMode(PIN_Z_STEP, OUTPUT); digitalWrite(PIN_Z_STEP, LOW);
  pinMode(PIN_Z_DIR,  OUTPUT); digitalWrite(PIN_Z_DIR,  LOW);
  pinMode(PIN_Z_EN,   OUTPUT); digitalWrite(PIN_Z_EN,   HIGH);
  pinMode(PIN_Z_LIMIT, INPUT_PULLUP);

  ledcAttach(PIN_HEAT_PWM, 1000, 8);
  setHeatPct(0);

  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  pinMode(PIN_HX_DT,  INPUT);
  pinMode(PIN_HX_SCK, OUTPUT);
  digitalWrite(PIN_HX_SCK, LOW);
  delay(80);
  hxTare();

  if (initAdxl345()) {
    Serial.printf("[ADXL345] SPI OK: DEVID=0x%02X (3200Hz, +-16g FULL_RES)\n", adxlDevId);
  } else {
    Serial.printf("[ADXL345] Not detected (DEVID=0x%02X)\n", adxlDevId);
  }

  Serial.println("BOOT:OK (V2 Fast+Safe+AutoProbe)");
}

void loop() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n') {
      handleCommand(cmdBuf);
      cmdBuf = "";
    } else if (c != '\r' && cmdBuf.length() < 128) {
      cmdBuf += c;
    }
  }

  if (autoReport && millis() - lastReportMs >= 450) {
    lastReportMs = millis();
    printStatusLine();
  }
}
