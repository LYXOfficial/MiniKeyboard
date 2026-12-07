#pragma once

#include <stdint.h>

class BatteryMonitor {
public:
  void begin();
  void sampleNow();

  // Call periodically from loop(); returns true if reported percent changed.
  bool update(uint32_t nowMs);

  uint16_t getAdcMv() const { return _adcMv; }
  uint16_t getVoltageMv() const { return _batMv; }
  uint8_t  getPercent() const { return _percent; }
  bool     isLow() const;
  bool     isCritical() const;
  bool     shouldShutdown(uint32_t nowMs);

private:
  uint16_t readTrimmedAdcMv() const;
  static uint8_t voltageToPercent(uint16_t mv);

  uint16_t _adcMv           = 0;
  uint16_t _batMv           = 0;
  uint16_t _latchedBatMv    = 0;
  float    _filteredBatMv   = 0.0f;
  uint8_t  _percent         = 100;
  uint8_t  _riseStreak      = 0;
  uint8_t  _jumpStreak      = 0;
  int8_t   _jumpDir         = 0;
  uint32_t _lastSampleMs    = 0;
  uint32_t _shutdownStartMs = 0;
  bool     _hasReading      = false;
};
