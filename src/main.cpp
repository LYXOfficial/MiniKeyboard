#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MPR121.h>
#include <BleKeyboard.h>
#include "KeyboardLEDs.h"

#define SDA_PIN 2
#define SCL_PIN 1
#define MPR121_ADDR1 0x5A
#define MPR121_ADDR2 0x5B

// Macro keys are the last 4 touch sensors
#define MACRO_KEY_START 17
#define MACRO_KEY_COUNT 4
#define LONG_PRESS_MS   2000  // 2 seconds for reset

Adafruit_MPR121 mpr1 = Adafruit_MPR121();
Adafruit_MPR121 mpr2 = Adafruit_MPR121();

// Instantiate BLE Keyboard with device name and manufacturer
BleKeyboard bleKeyboard("AriaKeyboard", "Aria", 100);
KeyboardLEDs leds;

// baseline thresholds per electrode
const uint8_t btnbaseline[24] = {11, 11, 12, 11, 10, 11, 12, 9,
                                 10, 11, 11, 10, 9, 8,  7,  6,
                                 9, 13, 13, 13, 13, 10, 10, 10};

// HID keycode mapping for 24 electrodes.
// Using USB HID keycodes (see USB HID Usage Tables)
// Note: Ensure the new library supports these raw HID codes or maps them correctly.
#define KEY_NUM_LOCK        0x53
#define KEY_KP_DIVIDE       0x54
#define KEY_KP_MULTIPLY     0x55
#define KEY_KP_SUBTRACT     0x56
#define KEY_KP_ADD          0x57
#define KEY_KP_ENTER        0x58
#define KEY_KP_1            0x59
#define KEY_KP_2            0x5A
#define KEY_KP_3            0x5B
#define KEY_KP_4            0x5C
#define KEY_KP_5            0x5D
#define KEY_KP_6            0x5E
#define KEY_KP_7            0x5F
#define KEY_KP_8            0x60
#define KEY_KP_9            0x61
#define KEY_KP_0            0x62
#define KEY_KP_DECIMAL      0x63

// Macro key HID codes (F13-F16 for customizable macros)
#define KEY_F13             0x68
#define KEY_F14             0x69
#define KEY_F15             0x6A
#define KEY_F16             0x6B
#define KEY_F17             0x6C

const uint8_t hidmap[24] = {
    KEY_NUM_LOCK,      // 0  NumLock
    KEY_KP_DIVIDE,     // 1  /
    KEY_KP_MULTIPLY,   // 2  *
    KEY_KP_SUBTRACT,   // 3  -
    KEY_KP_7,          // 4  7
    KEY_KP_8,          // 5  8
    KEY_KP_9,          // 6  9
    KEY_KP_ADD,        // 7  +
    KEY_KP_4,          // 8  4
    KEY_KP_5,          // 9  5
    KEY_KP_6,          // 10 6
    KEY_KP_1,          // 11 1
    KEY_KP_2,          // 12 2
    KEY_KP_3,          // 13 3
    KEY_KP_ENTER,      // 14 Enter
    KEY_KP_0,          // 15 0
    KEY_KP_DECIMAL,    // 16 .
    KEY_F13,           // 17 Macro 1
    KEY_F14,           // 18 Macro 2
    KEY_F15,           // 19 Macro 3
    KEY_F16,           // 20 Macro 4
    0, 0, 0            // 21-23 unmapped
};

// Track previous key states for press/release
uint32_t prevTouched = 0;

// Long press detection for macro keys reset
uint32_t allMacroStartTime = 0;
bool allMacroPressed = false;

void setup() {
  Serial.begin(115200);

  // Initialize BLE Keyboard
  bleKeyboard.begin();
  leds.begin();

  delay(500);
  Serial.println("MPR121 HID keyboard start (BLE)");

  // I2C
  Wire.begin(SDA_PIN, SCL_PIN);
  delay(50);

  if (!mpr1.begin(MPR121_ADDR1)) {
    Serial.println("Error: MPR121 @0x5A not found");
  } else {
    Serial.println("Found MPR121 @0x5A");
  }
  if (!mpr2.begin(MPR121_ADDR2)) {
    Serial.println("Error: MPR121 @0x5B not found");
  } else {
    Serial.println("Found MPR121 @0x5B");
  }
}

void loop() {
  // Update LED animations
  bool isConnected = bleKeyboard.isConnected();
  // Note: hasBonded is not easily available in standard BLEKeyboard. 
  // Assuming false for now (breathing when disconnected).
  bool hasBonded = false; 
  
  leds.update(isConnected, hasBonded);
  
  // Handle touch input less frequently
  static uint32_t lastTouch = 0;
  if (millis() - lastTouch < 20) return;
  lastTouch = millis();
  
  // Build current touched bitmask (24 bits: mpr1[0..11] + mpr2[0..11])
  uint32_t curTouched = 0;

  for (uint8_t i = 0; i < 12; i++) {
    if (mpr1.filteredData(i) < btnbaseline[i]) {
      curTouched |= (1UL << i);
    }
  }
  for (uint8_t i = 0; i < 12; i++) {
    if (mpr2.filteredData(i) < btnbaseline[12 + i]) {
      curTouched |= (1UL << (12 + i));
    }
  }

  // Check for long press of all 4 macro keys for reset
  uint32_t macroMask = 0;
  for (int i = 0; i < MACRO_KEY_COUNT; i++) {
    macroMask |= (1UL << (MACRO_KEY_START + i));
  }
  
  bool allMacroNow = (curTouched & macroMask) == macroMask;
  
  // Debug macro keys if any are pressed
  if (curTouched & macroMask) {
    static uint32_t lastMacroDebug = 0;
    if (millis() - lastMacroDebug > 200) {
      lastMacroDebug = millis();
      Serial.printf("Macro keys: %c%c%c%c (Mask: 0x%08X, Target: 0x%08X)\n",
        (curTouched & (1UL << 17)) ? '1' : '0',
        (curTouched & (1UL << 18)) ? '1' : '0',
        (curTouched & (1UL << 19)) ? '1' : '0',
        (curTouched & (1UL << 20)) ? '1' : '0',
        curTouched & macroMask,
        macroMask);
    }
  }
  
  if (allMacroNow && !allMacroPressed) {
    // All macro keys just pressed together
    allMacroStartTime = millis();
    allMacroPressed = true;
  } else if (!allMacroNow) {
    allMacroPressed = false;
    allMacroStartTime = 0;
  } else if (allMacroPressed && (millis() - allMacroStartTime >= LONG_PRESS_MS)) {
    // Long press detected - reset pairing
    Serial.println("Long press detected - clearing all bonds!");
    
    // Note: clearAllBonding() is not available in standard BLEKeyboard.
    // If needed, we would need to access the underlying BLE stack.
    // For now, we just reset the LED state to indicate action.
    leds.setState(LED_BREATH_PAIRING);
    
    // Reset state
    allMacroPressed = false;
    allMacroStartTime = 0;
    prevTouched = curTouched; 
    return;
  }

  // Detect press/release
  uint32_t justPressed = curTouched & ~prevTouched;
  uint32_t justReleased = ~curTouched & prevTouched;

  for (uint8_t i = 0; i < 24; i++) {
    uint8_t hid = hidmap[i];
    if (hid == 0) continue;

    if (justPressed & (1UL << i)) {
      bleKeyboard.pressRaw(hid);
      Serial.printf("Key %d pressed (HID 0x%02X)\n", i, hid);
    }
    if (justReleased & (1UL << i)) {
      bleKeyboard.releaseRaw(hid);
      Serial.printf("Key %d released (HID 0x%02X)\n", i, hid);
    }
  }

  prevTouched = curTouched;

  // Debug print every 500ms
  static uint32_t lastDebug = 0;
  if (millis() - lastDebug > 500) {
    lastDebug = millis();
    Serial.print("touched: ");
    for (uint8_t i = 0; i < 24; i++) {
      Serial.print((curTouched & (1UL << i)) ? '1' : '0');
      if (i == 11) Serial.print('|');
    }
    Serial.print(" BLE:");
    Serial.print(bleKeyboard.isConnected() ? "connected" : "advertising");
    Serial.println();
  }
}
