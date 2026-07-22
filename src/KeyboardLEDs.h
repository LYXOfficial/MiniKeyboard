#ifndef KEYBOARD_LEDS_H
#define KEYBOARD_LEDS_H

#include <Arduino.h>

// LED pins
#define LED_MACRO_0  4
#define LED_MACRO_1  5
#define LED_MACRO_2  6
#define LED_MACRO_3  7
#define LED_NUMLOCK  3

// Animation timing
#define BOOT_INTERVAL_MS    50
#define BREATH_PERIOD_MS    2000

// LED animation states
enum LEDState {
  LED_OFF,
  LED_BOOT_RUNNING,
  LED_BLINK_CONNECTING,
  LED_BREATH_PAIRING,
  LED_CONNECTED
};

class KeyboardLEDs {
public:
  KeyboardLEDs() : _ledState(LED_OFF), _ledTimer(0), _ledStep(0),
                   _flashTimer(0), _flashCount(0), _flashActive(false),
                   _numLockOn(false), _macroMask(0) {}

  void begin() {
    _setMacroLEDs(false, false, false, false);
    analogWrite(LED_NUMLOCK, 0);
    _ledState = LED_BOOT_RUNNING;
    _ledTimer = millis();
    _ledStep = 0;
  }

  // --- Called from main loop every iteration ---
  void update(bool isConnected, bool hasBonded, uint8_t macroTouched) {
    static bool _wasConnected = false;
    _macroMask = macroTouched;

    // Detect connect → trigger flash
    if (isConnected && !_wasConnected) {
      _flashActive = true;
      _flashCount = 0;
      _flashTimer = millis();
    }
    _wasConnected = isConnected;

    // Run connection flash (overrides everything while active)
    if (_flashActive) {
      _runFlash();
      return;
    }

    // Macro feedback LEDs → set directly
    _setMacroLEDs(macroTouched & 0x01, macroTouched & 0x02,
                  macroTouched & 0x04, macroTouched & 0x08);

    // If macro active, just do feedback (no animation)
    if (macroTouched) return;

    // State transitions
    if (isConnected && _ledState != LED_CONNECTED) {
      setState(LED_CONNECTED);
    } else if (!isConnected && _ledState == LED_CONNECTED) {
      setState(hasBonded ? LED_BLINK_CONNECTING : LED_BREATH_PAIRING);
    }

    // Animation
    switch (_ledState) {
      case LED_BOOT_RUNNING:
        _runBootSequence(hasBonded);
        break;
      case LED_BLINK_CONNECTING:
      case LED_BREATH_PAIRING:
        _runBreathAnimation();
        break;
      case LED_CONNECTED:
      case LED_OFF:
      default:
        break;
    }
  }

  void setNumLock(bool on) {
    _numLockOn = on;
    analogWrite(LED_NUMLOCK, on ? 255 : 0);
  }

  void setState(LEDState state) {
    if (_ledState != state) {
      _ledState = state;
      _ledTimer = millis();
      _ledStep = 0;
    }
  }

  LEDState getState() { return _ledState; }

private:
  LEDState _ledState;
  uint32_t _ledTimer;
  uint8_t  _ledStep;
  // Connection flash
  uint32_t _flashTimer;
  uint8_t  _flashCount;
  bool     _flashActive;
  // NumLock
  bool     _numLockOn;
  // Macro feedback
  uint8_t  _macroMask;

  void _setMacroLEDs(bool l0, bool l1, bool l2, bool l3) {
    analogWrite(LED_MACRO_0, l0 ? 255 : 0);
    analogWrite(LED_MACRO_1, l1 ? 255 : 0);
    analogWrite(LED_MACRO_2, l2 ? 255 : 0);
    analogWrite(LED_MACRO_3, l3 ? 255 : 0);
  }

  void _setMacroBrightness(uint8_t b) {
    analogWrite(LED_MACRO_0, b);
    analogWrite(LED_MACRO_1, b);
    analogWrite(LED_MACRO_2, b);
    analogWrite(LED_MACRO_3, b);
  }

  void _runFlash() {
    // 2 blinks: on→off→on→off, ~250ms each phase (~500ms interval)
    uint32_t now = millis();
    if (now - _flashTimer >= 250) {
      _flashTimer = now;
      _flashCount++;
    }
    if (_flashCount >= 4) {
      _flashActive = false;
      _setMacroBrightness(0);
      setState(LED_CONNECTED);
    } else {
      _setMacroBrightness((_flashCount % 2) ? 0 : 255);
    }
  }

  void _runBootSequence(bool hasBonded) {
    uint32_t now = millis();
    if (now - _ledTimer >= BOOT_INTERVAL_MS) {
      _ledTimer = now;
      _setMacroLEDs(_ledStep == 0, _ledStep == 1, _ledStep == 2, _ledStep == 3);
      _ledStep++;
      if (_ledStep >= 4) {
        _setMacroLEDs(false, false, false, false);
        _ledState = hasBonded ? LED_BLINK_CONNECTING : LED_BREATH_PAIRING;
        _ledTimer = now;
        _ledStep = 0;
      }
    }
  }

  void _runBreathAnimation() {
    uint32_t now = millis();
    uint32_t elapsed = (now - _ledTimer) % BREATH_PERIOD_MS;
    float phase = (float)elapsed / BREATH_PERIOD_MS * 2.0 * PI;
    int brightness = (int)((sin(phase - PI / 2) + 1.0) * 127.5);
    _setMacroBrightness(brightness);
  }
};

#endif
