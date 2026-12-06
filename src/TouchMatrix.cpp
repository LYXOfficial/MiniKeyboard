#include "TouchMatrix.h"

#include <Arduino.h>
#include <Wire.h>
#include <algorithm>

namespace {
constexpr uint8_t  CAL_SAMPLES        = 16;
constexpr uint8_t  CAL_TRIM           = 3;
constexpr uint32_t CAL_INTERVAL_MS    = 15;
constexpr uint32_t DRIFT_UPDATE_MS    = 250;
constexpr uint32_t DRIFT_IDLE_MIN_MS  = 2500;
constexpr float    DRIFT_ALPHA        = 0.005f;

// Tune MPR121 for high-capacitance PCB touch pads:
// One-shot Auto-Config (ACE=1, ARE=0) scales each pad's CDC/CDT to ~700 counts
// (50x higher SNR than default 16uA/0.5us), with fast 4-sample / 1ms filtering!
void configureMpr121HighSnr(Adafruit_MPR121& mpr) {
  mpr.writeRegister(MPR121_ECR, 0x00);         // Stop mode before editing config
  mpr.writeRegister(MPR121_CONFIG1, 0x20);     // FFI=00 (6 samples), CDC=32uA initial
  mpr.writeRegister(MPR121_CONFIG2, 0x20);     // CDT=0.5us base, SFI=00 (4 samples), ESI=000 (1ms)
  mpr.writeRegister(MPR121_UPLIMIT, 200);      // 3.3V USL = (3.3-0.7)/3.3 * 256
  mpr.writeRegister(MPR121_TARGETLIMIT, 180);  // Target ~720 counts (180 * 4)
  mpr.writeRegister(MPR121_LOWLIMIT, 130);     // LSL = 0.65 * USL
  // FFI=00, RETRY=10 (4 retries), BVA=10, ARE=0 (no surprise mid-typing reconfig), ACE=1
  mpr.writeRegister(MPR121_AUTOCONFIG0, 0b00101001);
  mpr.writeRegister(MPR121_AUTOCONFIG1, 0x00);
  // Start all 12 electrodes with baseline tracking initialized to current auto-config values
  mpr.writeRegister(MPR121_ECR, 0b10001100);
}

bool readMpr121Burst(uint8_t addr, uint16_t* dst12) {
  Wire.beginTransmission(addr);
  Wire.write(MPR121_FILTDATA_0L);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }
  uint8_t got = Wire.requestFrom(addr, static_cast<uint8_t>(24));
  if (got < 24) {
    return false;
  }
  for (uint8_t i = 0; i < 12; ++i) {
    uint8_t lo = Wire.read();
    uint8_t hi = Wire.read();
    dst12[i]   = static_cast<uint16_t>(lo | ((hi & 0x03) << 8));
  }
  return true;
}
}  // namespace

bool TouchMatrix::begin(uint8_t pressPct, uint8_t releasePct) {
  setSensitivity(pressPct, releasePct);

  Wire.begin(BoardConfig::PIN_I2C_SDA, BoardConfig::PIN_I2C_SCL);
  Wire.setClock(BoardConfig::I2C_CLOCK_HZ);
  delay(40);

  _mpr1Ok = _mpr1.begin(BoardConfig::MPR121_ADDR_1);
  if (_mpr1Ok) {
    configureMpr121HighSnr(_mpr1);
  }
  _mpr2Ok = _mpr2.begin(BoardConfig::MPR121_ADDR_2);
  if (_mpr2Ok) {
    configureMpr121HighSnr(_mpr2);
  }

  delay(60);  // Allow MPR121 one-shot Auto-Config to settle across all 24 pads
  calibrate();
  return _mpr1Ok || _mpr2Ok;
}

void TouchMatrix::setSensitivity(uint8_t pressPct, uint8_t releasePct) {
  if (pressPct >= 50 && pressPct <= 97 && releasePct > pressPct && releasePct <= 99) {
    _pressPct   = pressPct;
    _releasePct = releasePct;
  }
}

void TouchMatrix::readAllFiltered() {
  if (_mpr1Ok) {
    if (!readMpr121Burst(BoardConfig::MPR121_ADDR_1, &_lastRaw[0])) {
      for (uint8_t i = 0; i < 12; ++i) _lastRaw[i] = _mpr1.filteredData(i);
    }
  } else {
    for (uint8_t i = 0; i < 12; ++i) _lastRaw[i] = 0;
  }

  if (_mpr2Ok) {
    if (!readMpr121Burst(BoardConfig::MPR121_ADDR_2, &_lastRaw[12])) {
      for (uint8_t i = 0; i < 12; ++i) _lastRaw[12 + i] = _mpr2.filteredData(i);
    }
  } else {
    for (uint8_t i = 0; i < 12; ++i) _lastRaw[12 + i] = 0;
  }
}

void TouchMatrix::calibrate() {
  uint16_t buf[BoardConfig::KEY_COUNT][CAL_SAMPLES];
  for (uint8_t s = 0; s < CAL_SAMPLES; ++s) {
    delay(CAL_INTERVAL_MS);
    readAllFiltered();
    for (uint8_t i = 0; i < BoardConfig::KEY_COUNT; ++i) {
      buf[i][s] = _lastRaw[i];
    }
  }

  uint32_t now = millis();
  for (uint8_t i = 0; i < BoardConfig::KEY_COUNT; ++i) {
    std::sort(buf[i], buf[i] + CAL_SAMPLES);
    uint32_t sum = 0;
    for (uint8_t s = CAL_TRIM; s < CAL_SAMPLES - CAL_TRIM; ++s) {
      sum += buf[i][s];
    }
    _baseline[i]    = static_cast<float>(sum) / static_cast<float>(CAL_SAMPLES - 2 * CAL_TRIM);
    _idleSinceMs[i] = now;
  }

  _hystState      = 0;
  _prevRawMask    = 0;
  _debouncedMask  = 0;
  _lastDriftMs    = now;
  _palmLocked     = false;
  _palmStartMs    = 0;
  _palmClearSince = 0;
}

float TouchMatrix::pressThreshold(uint8_t index) const {
  if (index >= BoardConfig::KEY_COUNT) return 0.0f;
  float b = _baseline[index];
  if (b <= 1.0f) return 0.0f;
  float t = b * (static_cast<float>(_pressPct) / 100.0f);
  // Guarantee at least 1.3 counts drop below baseline for clean press on low baselines
  float maxT = b - ((b >= 10.0f) ? 1.5f : 1.2f);
  if (t > maxT) t = maxT;
  return (t < 0.0f) ? 0.0f : t;
}

float TouchMatrix::releaseThreshold(uint8_t index) const {
  if (index >= BoardConfig::KEY_COUNT) return 0.0f;
  float b = _baseline[index];
  if (b <= 1.0f) return 0.0f;
  float pt = pressThreshold(index);
  float rt = b * (static_cast<float>(_releasePct) / 100.0f);
  // Cap release threshold below baseline so recovering within 1 count releases crisply (no stickiness!)
  float maxRt = b - 0.8f;
  if (rt > maxRt) rt = maxRt;
  if (rt < pt) rt = pt;
  return rt;
}

void TouchMatrix::updateBaselineDrift(uint32_t nowMs) {
  if (nowMs - _lastDriftMs < DRIFT_UPDATE_MS) return;
  _lastDriftMs = nowMs;

  for (uint8_t i = 0; i < BoardConfig::KEY_COUNT; ++i) {
    if (BoardConfig::HID_KEYMAP[i] == BoardConfig::KEY_NONE) continue;
    if (_debouncedMask & (1UL << i)) {
      _idleSinceMs[i] = nowMs;
      continue;
    }
    if (nowMs - _idleSinceMs[i] < DRIFT_IDLE_MIN_MS) continue;

    float b   = _baseline[i];
    float val = static_cast<float>(_lastRaw[i]);
    if (b <= 1.0f) continue;

    // Only track gentle environmental drift when clearly idle (not near touch threshold)
    if (val >= b * 0.94f && val <= b * 1.15f) {
      _baseline[i] = b + (val - b) * DRIFT_ALPHA;
    }
  }
}

TouchScanResult TouchMatrix::scan(uint32_t nowMs) {
  readAllFiltered();

  constexpr uint32_t kNumpadMask = (1UL << BoardConfig::MACRO_START) - 1UL;  // keys 0..16

  uint32_t curHyst = 0;
  for (uint8_t i = 0; i < BoardConfig::KEY_COUNT; ++i) {
    if (_baseline[i] <= 1.0f) continue;
    const uint32_t bit = (1UL << i);
    const float    val = static_cast<float>(_lastRaw[i]);
    const bool     was = (_hystState & bit) != 0;

    if (!was) {
      if (val < pressThreshold(i)) {
        curHyst |= bit;
      }
    } else {
      if (val < releaseThreshold(i)) {
        curHyst |= bit;
      }
    }
  }
  _hystState = curHyst;

  // Count active numpad keys BEFORE debounce (pre-debounce palm surge detection!)
  const uint8_t rawNumpadCount = static_cast<uint8_t>(__builtin_popcount(curHyst & kNumpadMask));
  const uint8_t rawTotalCount  = static_cast<uint8_t>(__builtin_popcount(curHyst));

  // Symmetric 2-frame debounce on top of high-SNR hysteresis: eliminates edge jitter completely
  uint32_t defPressed   = curHyst & _prevRawMask;
  uint32_t defReleased  = ~curHyst & ~_prevRawMask;
  uint32_t newDebounced = defPressed | (_debouncedMask & ~defReleased);

  const uint8_t heldNumpadCount = static_cast<uint8_t>(__builtin_popcount(newDebounced & kNumpadMask));

  // Smart Palm / Whole-Pad Smudge Rejection
  bool palmTrigger = (rawNumpadCount >= BoardConfig::PALM_RAW_NUMPAD_KEYS) ||
                     (heldNumpadCount >= BoardConfig::PALM_HELD_NUMPAD_KEYS) ||
                     (rawTotalCount >= 6);

  TouchScanResult res;

  if (!_palmLocked && palmTrigger) {
    _palmLocked     = true;
    _palmStartMs    = nowMs;
    _palmClearSince = 0;
    // Immediately release any keys that were previously held before palm landed
    res.justReleased = _debouncedMask;
    res.held         = 0;
    res.justPressed  = 0;
    res.palmRejected = true;
    _prevRawMask     = curHyst;
    _debouncedMask   = 0;
    return res;
  }

  if (_palmLocked) {
    res.palmRejected = true;
    _prevRawMask     = curHyst;
    _debouncedMask   = 0;

    if (rawTotalCount == 0) {
      if (_palmClearSince == 0) {
        _palmClearSince = nowMs;
      } else if (nowMs - _palmClearSince >= BoardConfig::PALM_RELEASE_COOLDOWN_MS) {
        _palmLocked      = false;
        _palmClearSince  = 0;
        res.palmRejected = false;
      }
    } else {
      _palmClearSince = 0;
      // If >= 6 keys stay collapsed continuously for > 6s (e.g. power/environment shift),
      // auto-recalibrate to recover instead of staying permanently stuck!
      if (rawTotalCount >= 6 && (nowMs - _palmStartMs) >= BoardConfig::PALM_AUTO_RECAL_MS) {
        calibrate();
        res.palmRejected     = false;
        res.autoRecalibrated = true;
      }
    }
    return res;
  }

  res.held         = newDebounced;
  res.justPressed  = newDebounced & ~_debouncedMask;
  res.justReleased = ~newDebounced & _debouncedMask;

  _prevRawMask   = curHyst;
  _debouncedMask = newDebounced;

  updateBaselineDrift(nowMs);
  return res;
}

uint16_t TouchMatrix::rawValue(uint8_t index) const {
  return (index < BoardConfig::KEY_COUNT) ? _lastRaw[index] : 0;
}

float TouchMatrix::baseline(uint8_t index) const {
  return (index < BoardConfig::KEY_COUNT) ? _baseline[index] : 0.0f;
}
