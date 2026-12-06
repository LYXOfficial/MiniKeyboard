#pragma once

#include <Adafruit_MPR121.h>
#include <stdint.h>
#include "BoardConfig.h"

struct TouchScanResult {
  uint32_t held             = 0;
  uint32_t justPressed      = 0;
  uint32_t justReleased     = 0;
  bool     palmRejected     = false;
  bool     autoRecalibrated = false;
};

class TouchMatrix {
public:
  bool begin(uint8_t pressPct, uint8_t releasePct);
  void calibrate();
  void setSensitivity(uint8_t pressPct, uint8_t releasePct);

  TouchScanResult scan(uint32_t nowMs);

  uint16_t rawValue(uint8_t index) const;
  float    baseline(uint8_t index) const;
  float    pressThreshold(uint8_t index) const;
  float    releaseThreshold(uint8_t index) const;

  uint8_t pressPct() const { return _pressPct; }
  uint8_t releasePct() const { return _releasePct; }
  bool    mpr1Ready() const { return _mpr1Ok; }
  bool    mpr2Ready() const { return _mpr2Ok; }

private:
  void readAllFiltered();
  void updateBaselineDrift(uint32_t nowMs);

  Adafruit_MPR121 _mpr1;
  Adafruit_MPR121 _mpr2;
  bool            _mpr1Ok = false;
  bool            _mpr2Ok = false;

  uint8_t  _pressPct   = BoardConfig::DEFAULT_PRESS_PCT;
  uint8_t  _releasePct = BoardConfig::DEFAULT_RELEASE_PCT;

  uint16_t _lastRaw[BoardConfig::KEY_COUNT]  = {0};
  float    _baseline[BoardConfig::KEY_COUNT] = {0.0f};
  uint32_t _idleSinceMs[BoardConfig::KEY_COUNT] = {0};

  uint32_t _hystState       = 0;
  uint32_t _prevRawMask     = 0;
  uint32_t _debouncedMask   = 0;
  uint32_t _lastDriftMs     = 0;

  // Smart palm / whole-pad smudge rejection state
  bool     _palmLocked      = false;
  uint32_t _palmStartMs     = 0;
  uint32_t _palmClearSince  = 0;
  uint32_t _lastActiveMs    = 0;
};
