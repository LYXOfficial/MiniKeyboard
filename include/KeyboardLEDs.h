#pragma once

#include <stdint.h>
#include "SettingsStore.h"

class KeyboardLEDs {
public:
  void begin(TransportMode mode);

  void setNumLock(bool on);
  void setMode(TransportMode mode) { _mode = mode; }

  // Non-blocking visual overlays
  void showBatteryGauge(uint8_t percent, uint32_t durationMs = 2500);
  void showModeSwitchFeedback(TransportMode nextMode);
  void showShutdownFeedback();
  void showCalibrating(bool active);
  void showActionConfirm(uint8_t flashes = 3);
  void setPalmRejected(bool active) { _palmRejected = active; }

  // Set hold progress bar: 0 = inactive, 1..4 = bars lit, 5 = rapid alert
  void setHoldProgress(uint8_t level);

  // Call every loop iteration
  void update(uint32_t nowMs, bool isConnected, bool hasBonded,
              uint8_t macroMask, bool lowBattery, bool criticalBattery = false);

private:
  enum class BaseState : uint8_t {
    BOOT,
    IDLE_WAITING,
    CONNECTED,
  };

  void writeMacroPwm(uint8_t i, uint8_t value);
  void writeAllMacroPwm(uint8_t value);
  void writeMacroBits(uint8_t bits, uint8_t brightness = 255);
  void renderBoot(uint32_t nowMs);
  void renderWaiting(uint32_t nowMs, bool hasBonded);
  void renderBattery(uint32_t nowMs);

  TransportMode _mode        = TransportMode::BLE;
  BaseState     _state       = BaseState::BOOT;
  bool          _wasConnected = false;
  bool          _numLockOn   = false;
  bool          _numLockInit = false;

  uint8_t  _lastPwm[4]       = {0xFF, 0xFF, 0xFF, 0xFF};
  uint32_t _stateStartMs     = 0;

  // Connection / action flash overlay
  bool     _flashActive      = false;
  uint32_t _flashStartMs     = 0;
  uint8_t  _flashTotalPhases = 0;
  uint16_t _flashPhaseMs     = 140;

  // Battery gauge overlay
  bool     _batteryActive    = false;
  uint8_t  _batteryPercent   = 100;
  uint32_t _batteryEndMs     = 0;

  // Hold progress overlay (0 = off, 1..4 = bars, 5 = warning blink)
  uint8_t  _holdLevel        = 0;

  // Calibrating & palm rejection flags
  bool     _calibrating      = false;
  bool     _palmRejected     = false;
};
