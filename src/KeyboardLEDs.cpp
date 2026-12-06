#include "KeyboardLEDs.h"

#include <Arduino.h>
#include <math.h>
#include "BoardConfig.h"

namespace {
constexpr uint8_t kMacroPins[4] = {
    BoardConfig::PIN_LED_MACRO_0,
    BoardConfig::PIN_LED_MACRO_1,
    BoardConfig::PIN_LED_MACRO_2,
    BoardConfig::PIN_LED_MACRO_3,
};

constexpr uint32_t BOOT_STEP_MS        = 70;
constexpr uint32_t BREATH_PAIR_MS      = 2400;
constexpr uint32_t BREATH_RECONN_MS    = 1100;
constexpr uint32_t USB_WAIT_STEP_MS    = 320;
constexpr uint32_t LOW_BAT_PERIOD_MS   = 10000;
}  // namespace

void KeyboardLEDs::begin(TransportMode mode) {
  _mode         = mode;
  _state        = BaseState::BOOT;
  _stateStartMs = millis();
  _wasConnected = false;
  _flashActive  = false;
  _batteryActive = false;
  _holdLevel    = 0;
  _calibrating  = false;

  for (uint8_t i = 0; i < 4; ++i) {
    _lastPwm[i] = 0xFF;
    writeMacroPwm(i, 0);
  }
  _numLockInit = false;
  setNumLock(false);
}

void KeyboardLEDs::writeMacroPwm(uint8_t i, uint8_t value) {
  if (i >= 4) return;
  if (_lastPwm[i] == value) return;
  _lastPwm[i] = value;
  analogWrite(kMacroPins[i], value);
}

void KeyboardLEDs::writeAllMacroPwm(uint8_t value) {
  for (uint8_t i = 0; i < 4; ++i) {
    writeMacroPwm(i, value);
  }
}

void KeyboardLEDs::writeMacroBits(uint8_t bits, uint8_t brightness) {
  for (uint8_t i = 0; i < 4; ++i) {
    writeMacroPwm(i, (bits & (1U << i)) ? brightness : 0);
  }
}

void KeyboardLEDs::setNumLock(bool on) {
  if (_numLockInit && _numLockOn == on) return;
  _numLockInit = true;
  _numLockOn   = on;
  analogWrite(BoardConfig::PIN_LED_NUMLOCK, on ? 255 : 0);
}

void KeyboardLEDs::showBatteryGauge(uint8_t percent, uint32_t durationMs) {
  _batteryPercent = percent;
  _batteryEndMs   = millis() + durationMs;
  _batteryActive  = true;
}

void KeyboardLEDs::showModeSwitchFeedback(TransportMode nextMode) {
  // Blocking brief visual confirmation right before reboot
  if (nextMode == TransportMode::USB) {
    // Outward sweep for USB mode
    const uint8_t frames[] = {0b0110, 0b1001, 0b1111, 0b0000, 0b1111, 0b0000};
    for (uint8_t f : frames) {
      writeMacroBits(f, 255);
      delay(90);
    }
  } else {
    // Left-to-right sweep for BLE mode
    const uint8_t frames[] = {0b0001, 0b0010, 0b0100, 0b1000, 0b1111, 0b0000};
    for (uint8_t f : frames) {
      writeMacroBits(f, 255);
      delay(90);
    }
  }
}

void KeyboardLEDs::showShutdownFeedback() {
  setNumLock(false);
  for (int i = 0; i < 5; ++i) {
    writeAllMacroPwm(255);
    delay(90);
    writeAllMacroPwm(0);
    delay(90);
  }
}

void KeyboardLEDs::showCalibrating(bool active) {
  _calibrating = active;
  if (active) {
    writeMacroBits(0b0110, 180);
  }
}

void KeyboardLEDs::showActionConfirm(uint8_t flashes) {
  _flashActive      = true;
  _flashStartMs     = millis();
  _flashTotalPhases = flashes * 2;
  _flashPhaseMs     = 110;
}

void KeyboardLEDs::setHoldProgress(uint8_t level) {
  _holdLevel = level;
}

void KeyboardLEDs::renderBoot(uint32_t nowMs) {
  uint32_t step = (nowMs - _stateStartMs) / BOOT_STEP_MS;
  if (_mode == TransportMode::BLE) {
    // Left -> right single sweep (4 steps)
    if (step < 4) {
      writeMacroBits(static_cast<uint8_t>(1U << step), 255);
      return;
    }
  } else {
    // USB mode: center-outward double sweep (4 steps)
    static constexpr uint8_t kUsbFrames[4] = {0b0110, 0b1001, 0b0110, 0b1001};
    if (step < 4) {
      writeMacroBits(kUsbFrames[step], 255);
      return;
    }
  }
  writeAllMacroPwm(0);
  _state        = BaseState::IDLE_WAITING;
  _stateStartMs = nowMs;
}

void KeyboardLEDs::renderWaiting(uint32_t nowMs, bool hasBonded) {
  if (_mode == TransportMode::USB) {
    // Crisp alternating pairs while waiting for USB host enumeration
    uint32_t phase = ((nowMs - _stateStartMs) / USB_WAIT_STEP_MS) & 1U;
    writeMacroBits(phase ? 0b1010 : 0b0101, 160);
    return;
  }

  // BLE waiting: faster pulse when reconnecting to bonded host, slow breath when pairing
  uint32_t period = hasBonded ? BREATH_RECONN_MS : BREATH_PAIR_MS;
  uint32_t elapsed = (nowMs - _stateStartMs) % period;
  float    angle   = (static_cast<float>(elapsed) / static_cast<float>(period)) * 2.0f * PI;
  uint8_t  val     = static_cast<uint8_t>((sinf(angle - PI * 0.5f) + 1.0f) * 110.0f);
  writeAllMacroPwm(val);
}

void KeyboardLEDs::renderBattery(uint32_t nowMs) {
  if (static_cast<int32_t>(nowMs - _batteryEndMs) >= 0) {
    _batteryActive = false;
    writeAllMacroPwm(0);
    return;
  }

  if (_batteryPercent < BoardConfig::BAT_LOW_THRESHOLD_PCT) {
    // Low battery: blink LED1 rapidly
    bool on = ((nowMs / 160) & 1U) == 0;
    writeMacroBits(on ? 0b0001 : 0b0000, 255);
    return;
  }

  uint8_t bars = 1;
  if (_batteryPercent >= 78) {
    bars = 4;
  } else if (_batteryPercent >= 52) {
    bars = 3;
  } else if (_batteryPercent >= 26) {
    bars = 2;
  }

  uint8_t mask = static_cast<uint8_t>((1U << bars) - 1U);
  writeMacroBits(mask, 220);
}

void KeyboardLEDs::update(uint32_t nowMs, bool isConnected, bool hasBonded,
                          uint8_t macroMask, bool lowBattery, bool criticalBattery) {
  // Edge detection on host connection -> confirmation flash
  if (isConnected && !_wasConnected) {
    _flashActive      = true;
    _flashStartMs     = nowMs;
    _flashTotalPhases = (_mode == TransportMode::USB) ? 6 : 4;  // 3 blinks USB, 2 blinks BLE
    _flashPhaseMs     = 140;
    _state            = BaseState::CONNECTED;
    _stateStartMs     = nowMs;
  } else if (!isConnected && _wasConnected) {
    _state        = BaseState::IDLE_WAITING;
    _stateStartMs = nowMs;
  }
  _wasConnected = isConnected;

  // Priority 1: Calibration indicator
  if (_calibrating) {
    uint32_t p = (nowMs / 120) % 4;
    static constexpr uint8_t kCalFrames[4] = {0b1001, 0b0110, 0b1111, 0b0110};
    writeMacroBits(kCalFrames[p], 200);
    return;
  }

  // Priority 2: Hold-gesture progress bar
  if (_holdLevel > 0) {
    if (_holdLevel >= 5) {
      bool on = ((nowMs / 90) & 1U) == 0;
      writeAllMacroPwm(on ? 255 : 0);
    } else {
      uint8_t mask = static_cast<uint8_t>((1U << _holdLevel) - 1U);
      writeMacroBits(mask, 255);
    }
    return;
  }

  // Priority 2.5: Palm / whole-pad rejection visual cue (outer LEDs breathing)
  if (_palmRejected) {
    uint32_t elapsed = nowMs % 700;
    float    angle   = (static_cast<float>(elapsed) / 700.0f) * 2.0f * PI;
    uint8_t  val     = static_cast<uint8_t>((sinf(angle - PI * 0.5f) + 1.0f) * 90.0f);
    writeMacroPwm(0, val);
    writeMacroPwm(1, 0);
    writeMacroPwm(2, 0);
    writeMacroPwm(3, val);
    return;
  }

  // Priority 3: Connection / action confirmation flash
  if (_flashActive) {
    uint32_t phase = (nowMs - _flashStartMs) / _flashPhaseMs;
    if (phase >= _flashTotalPhases) {
      _flashActive = false;
      writeAllMacroPwm(0);
    } else {
      writeAllMacroPwm((phase & 1U) == 0 ? 255 : 0);
      return;
    }
  }

  // Priority 4: Battery gauge overlay
  if (_batteryActive) {
    renderBattery(nowMs);
    return;
  }

  // Priority 5: Boot animation
  if (_state == BaseState::BOOT) {
    renderBoot(nowMs);
    return;
  }

  // Priority 6: Active macro key press feedback when connected
  if (isConnected && macroMask != 0) {
    writeMacroBits(macroMask & 0x0F, 255);
    return;
  }

  // Priority 7: Base state rendering
  if (isConnected) {
    if (criticalBattery) {
      // Critical low battery (<=10%): brisk triple-wink on LED1 every 3s
      uint32_t slot = nowMs % 3000;
      bool wink = (slot < 90) || (slot >= 180 && slot < 270) || (slot >= 360 && slot < 450);
      writeMacroBits(wink ? 0b0001 : 0b0000, 180);
    } else if (lowBattery) {
      // Low battery (<=15%): subtle double-wink on LED1 every 10s
      uint32_t slot = nowMs % LOW_BAT_PERIOD_MS;
      bool wink = (slot < 100) || (slot >= 220 && slot < 320);
      writeMacroBits(wink ? 0b0001 : 0b0000, 90);
    } else {
      writeAllMacroPwm(0);
    }
  } else {
    renderWaiting(nowMs, hasBonded);
  }
}
