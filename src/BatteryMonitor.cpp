#include "BatteryMonitor.h"

#include <Arduino.h>
#include <algorithm>
#include "BoardConfig.h"

namespace {

constexpr uint32_t SAMPLE_INTERVAL_MS     = 5000;
constexpr uint32_t MIN_SAMPLE_GAP_MS      = 1500;
constexpr uint8_t  SAMPLE_COUNT           = 16;
constexpr uint8_t  TRIM_COUNT             = 4;     // Drop 4 lowest and 4 highest
constexpr float    DEADBAND_MV            = 6.0f;  // Ignore tiny +/-6mV ADC jitter
constexpr float    EMA_ALPHA_NORMAL       = 0.08f; // Smooth ~60s time constant at 5s interval
constexpr float    EMA_ALPHA_FAST         = 0.25f; // Faster tracking after sustained plug/unplug step
constexpr uint16_t PCT_DOWN_HYST_MV       = 12;    // Require >=12mV drop from last latch to step down
constexpr uint16_t PCT_UP_HYST_MV         = 35;    // Require >=35mV sustained rise to step up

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
  analogSetAttenuation(ADC_11db);
  // Warm up ADC channel before per-pin attenuation to avoid esp32-hal-adc warning
  (void)analogReadMilliVolts(BoardConfig::PIN_BAT_ADC);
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
  uint32_t nowMs = millis();
  if (_hasReading && (nowMs - _lastSampleMs < MIN_SAMPLE_GAP_MS)) {
    return;
  }

  _adcMv = readTrimmedAdcMv();
  float rawBatMv = static_cast<float>(_adcMv) *
                   BoardConfig::BAT_DIVIDER_RATIO *
                   BoardConfig::BAT_CALIBRATION_FACTOR;

  if (!_hasReading) {
    // Average 3 trimmed bursts at cold boot for a clean initial baseline
    uint32_t sumAdc = _adcMv;
    sumAdc += readTrimmedAdcMv();
    sumAdc += readTrimmedAdcMv();
    _adcMv = static_cast<uint16_t>(sumAdc / 3U);
    rawBatMv = static_cast<float>(_adcMv) *
               BoardConfig::BAT_DIVIDER_RATIO *
               BoardConfig::BAT_CALIBRATION_FACTOR;
    _filteredBatMv = rawBatMv;
    _batMv         = static_cast<uint16_t>(_filteredBatMv + 0.5f);
    _latchedBatMv  = _batMv;
    _percent       = voltageToPercent(_batMv);
    _hasReading    = true;
    _lastSampleMs  = nowMs;
    return;
  }

  float diff = rawBatMv - _filteredBatMv;
  float absDiff = (diff >= 0.0f) ? diff : -diff;

  if (absDiff <= DEADBAND_MV) {
    _jumpStreak = 0;
    _jumpDir    = 0;
  } else if (absDiff > 35.0f) {
    int8_t dir = (diff > 0.0f) ? 1 : -1;
    if (dir == _jumpDir) {
      if (_jumpStreak < 10) _jumpStreak++;
    } else {
      _jumpDir    = dir;
      _jumpStreak = 1;
    }
    // Reject one-off spikes; track quickly only after >=2 consecutive confirmed jumps
    float alpha = (_jumpStreak >= 2) ? EMA_ALPHA_FAST : 0.05f;
    _filteredBatMv += diff * alpha;
  } else {
    _jumpStreak = 0;
    _jumpDir    = 0;
    _filteredBatMv += diff * EMA_ALPHA_NORMAL;
  }

  // Apply 1.5mV display hysteresis so _batMv never flickers on X.49 <-> X.51 rounding edges
  float mvDiff = _filteredBatMv - static_cast<float>(_batMv);
  if (mvDiff >= 1.5f || mvDiff <= -1.5f) {
    _batMv = static_cast<uint16_t>(_filteredBatMv + 0.5f);
  }

  uint8_t candPct = voltageToPercent(_batMv);

  if (candPct < _percent) {
    _riseStreak = 0;
    if (_latchedBatMv >= _batMv + PCT_DOWN_HYST_MV) {
      _percent      = candPct;
      _latchedBatMv = _batMv;
    }
  } else if (candPct > _percent) {
    // Only allow percentage to rise on sustained voltage increase (e.g. charger connected),
    // preventing short-term load-recovery bounces during normal battery discharge.
    if (_batMv >= _latchedBatMv + PCT_UP_HYST_MV) {
      if (_riseStreak < 10) _riseStreak++;
      if (_riseStreak >= 2) {
        _percent      = candPct;
        _latchedBatMv = _batMv;
      }
    } else {
      _riseStreak = 0;
    }
  } else {
    _riseStreak = 0;
  }

  _lastSampleMs = nowMs;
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
