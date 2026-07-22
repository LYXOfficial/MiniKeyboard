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
#define BLINK_INTERVAL_MS   50
#define BREATH_PERIOD_MS    2000

// LED animation states
enum LEDState {
  LED_OFF,
  LED_BOOT_RUNNING,     // Running lights during boot
  LED_BLINK_CONNECTING, // Blinking while connecting (has pairing)
  LED_BREATH_PAIRING,   // Breathing while waiting for pairing (no paired devices)
  LED_CONNECTED         // All off when connected
};

class KeyboardLEDs {
public:
  KeyboardLEDs() : _ledState(LED_OFF), _ledTimer(0), _ledStep(0) {}

  void begin() {
    // Initialize macro LEDs - all off
    // Use analogWrite (LEDC) for smooth breathing
    _setMacroLEDs(false, false, false, false);
    _ledState = LED_BOOT_RUNNING;
    _ledTimer = millis();
    _ledStep = 0;
  }

  void setState(LEDState state) {
    if (_ledState != state) {
      _ledState = state;
      _ledTimer = millis();
      _ledStep = 0;
      if (state == LED_CONNECTED || state == LED_OFF) {
        _setMacroLEDs(false, false, false, false);
      }
    }
  }

  LEDState getState() {
    return _ledState;
  }

  void update(bool isConnected, bool hasBonded) {
    // Check for connection state changes
    static bool _wasConnected = false;
    
    if (isConnected && !_wasConnected) {
      // Just connected
      setState(LED_CONNECTED);
    } else if (!isConnected && _wasConnected) {
      // Just disconnected
      if (hasBonded) {
        setState(LED_BLINK_CONNECTING);
      } else {
        setState(LED_BREATH_PAIRING);
      }
    }
    _wasConnected = isConnected;
    
    // Run animation based on current state
    switch (_ledState) {
      case LED_BOOT_RUNNING:
        _runBootSequence(hasBonded);
        break;
      case LED_BLINK_CONNECTING:
        // Original code used _runBreathAnimation here despite the name
        _runBreathAnimation(); 
        break;
      case LED_BREATH_PAIRING:
        _runBreathAnimation();
        break;
      case LED_CONNECTED:
      case LED_OFF:
      default:
        // LEDs already off
        break;
    }
  }

private:
  LEDState _ledState;
  uint32_t _ledTimer;
  uint8_t _ledStep;

  void _setMacroLEDs(bool led4, bool led5, bool led6, bool led7) {
    analogWrite(LED_MACRO_0, led4 ? 255 : 0);
    analogWrite(LED_MACRO_1, led5 ? 255 : 0);
    analogWrite(LED_MACRO_2, led6 ? 255 : 0);
    analogWrite(LED_MACRO_3, led7 ? 255 : 0);
  }

  void _setMacroBrightness(uint8_t brightness) {
    analogWrite(LED_MACRO_0, brightness);
    analogWrite(LED_MACRO_1, brightness);
    analogWrite(LED_MACRO_2, brightness);
    analogWrite(LED_MACRO_3, brightness);
  }

  void _runBootSequence(bool hasBonded) {
    uint32_t now = millis();
    if (now - _ledTimer >= BOOT_INTERVAL_MS) {
      _ledTimer = now;
      // Turn on one LED at a time: 0->1->2->3
      _setMacroLEDs(_ledStep == 0, _ledStep == 1, _ledStep == 2, _ledStep == 3);
      _ledStep++;
      if (_ledStep >= 4) {
        _setMacroLEDs(false, false, false, false);
        // Boot sequence done, switch to next state
        if (hasBonded) {
          _ledState = LED_BLINK_CONNECTING;
        } else {
          _ledState = LED_BREATH_PAIRING;
        }
        _ledTimer = now;
        _ledStep = 0;
      }
    }
  }

  void _runBreathAnimation() {
    uint32_t now = millis();
    uint32_t elapsed = (now - _ledTimer) % BREATH_PERIOD_MS;
    
    // Calculate brightness 0-255 using sine approximation
    float phase = (float)elapsed / BREATH_PERIOD_MS * 2.0 * PI;
    // Sine wave shifted to 0-255 range
    int brightness = (int)((sin(phase - PI/2) + 1.0) * 127.5);
    
    _setMacroBrightness(brightness);
  }
};

#endif
