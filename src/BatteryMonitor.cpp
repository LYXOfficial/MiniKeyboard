#include "BatteryMonitor.h"

#include <Arduino.h>
#include <algorithm>
#include "BoardConfig.h"

namespace {

constexpr uint32_t SAMPLE_INTERVAL_MS = 5000;
constexpr uint8_t  SAMPLE_COUNT       = 16;
constexpr uint8_t  TRIM_COUNT         = 4;  // Drop 4 lowest and 4 highest

struct VoltagePoint {
  uint16_t mv;
  uint8_t  pct;
};

// Typical single-cell 3.7V LiPo discharge curve under light load
constexpr VoltagePoint kLipoCurve[] = {
    {4200, 100},
    {4120,  95},
    {4050,  88},
    {3960,  78},
    {3880,  66},
    {3820,  54},
    {3770,  42},
    {3720,  30},
    {3660,  18},
    {3580,  10},
    {3450,   3},
    {3300,   0},
};

}  // namespace

void BatteryMonitor::begin() {
  analogReadResolution(12);
  analogSetPinAttenuation(BoardConfig::PIN_BAT_ADC, ADC_11db);
  sampleNow();
}

uint16_t BatteryMonitor::readTrimmedAdcMv() const {
  uint16_t samples[SAMPLE_COUNT];
  for (uint8_t i = 0; i < SAMPLE_COUNT; ++i) {
    samples[i] = static_cast<uint16_t>(analogReadMilliVolts(BoardConfig::PIN_BAT_ADC));
  }
  std::sort(samples, samples + SAMPLE_COUNT);

  uint32_t sum = 0;
  for (uint8_t i = TRIM_COUNT; i < SAMPLE_COUNT - TRIM_COUNT; ++i) {
    sum += samples[i];
  }
  return static_cast<uint16_t>(sum / (SAMPLE_COUNT - 2 * TRIM_COUNT));
}

uint8_t BatteryMonitor::voltageToPercent(uint16_t mv) {
  constexpr size_t kCount = sizeof(kLipoCurve) / sizeof(kLipoCurve[0]);
  if (mv >= kLipoCurve[0].mv) return 100;
  if (mv <= kLipoCurve[kCount - 1].mv) return 0;

  for (size_t i = 0; i < kCount - 1; ++i) {
    const auto& hi = kLipoCurve[i];
    const auto& lo = kLipoCurve[i + 1];
    if (mv >= lo.mv) {
      uint32_t spanMv  = hi.mv - lo.mv;
      uint32_t spanPct = hi.pct - lo.pct;
      uint32_t offset  = mv - lo.mv;
      return static_cast<uint8_t>(lo.pct + (offset * spanPct + spanMv / 2) / spanMv);
    }
  }
  return 0;
}

void BatteryMonitor::sampleNow() {
  _adcMv = readTrimmedAdcMv();
  float rawBatMv = static_cast<float>(_adcMv) *
                   BoardConfig::BAT_DIVIDER_RATIO *
                   BoardConfig::BAT_CALIBRATION_FACTOR;

  if (!_hasReading) {
    _filteredBatMv = rawBatMv;
    _hasReading    = true;
  } else {
    // Gentle EMA to reject momentary BLE TX or touch load dips
    _filteredBatMv = _filteredBatMv * 0.80f + rawBatMv * 0.20f;
  }

  _batMv        = static_cast<uint16_t>(_filteredBatMv + 0.5f);
  _percent      = voltageToPercent(_batMv);
  _lastSampleMs = millis();
}

bool BatteryMonitor::update(uint32_t nowMs) {
  if (_hasReading && (nowMs - _lastSampleMs < SAMPLE_INTERVAL_MS)) {
    return false;
  }
  uint8_t prevPct = _percent;
  sampleNow();
  return _percent != prevPct;
}

bool BatteryMonitor::isLow() const {
  // Guard against unplugged/floating readings below 2500mV
  return _hasReading && _batMv >= 2500 && _percent <= BoardConfig::BAT_LOW_THRESHOLD_PCT;
}

bool BatteryMonitor::isCritical() const {
  return _hasReading && _batMv >= 2500 && _percent <= 10;
}

bool BatteryMonitor::shouldShutdown(uint32_t nowMs) {
  // Trigger deep-sleep over-discharge protection if real battery stays <= 3300 mV for 10s
  if (_hasReading && _batMv >= 2500 && _batMv <= 3300) {
    if (_shutdownStartMs == 0) {
      _shutdownStartMs = nowMs;
    } else if (nowMs - _shutdownStartMs >= 10000) {
      return true;
    }
  } else {
    _shutdownStartMs = 0;
  }
  return false;
}
