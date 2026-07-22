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
#define LONG_PRESS_MS   2000

Adafruit_MPR121 mpr1 = Adafruit_MPR121();
Adafruit_MPR121 mpr2 = Adafruit_MPR121();

BleKeyboard bleKeyboard("AriaKeyboard", "Aria", 100);
KeyboardLEDs leds;

// Per-electrode thresholds — calibrated at boot
uint8_t btnbaseline[24];

// HID keycodes (USB HID Usage Tables, Keyboard/Keypad page 0x07)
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

// Debounce: 2 consecutive readings in same state to confirm
uint32_t prevRaw = 0, prevDebounced = 0;
uint32_t allMacroStartTime = 0;
bool allMacroPressed = false;

void setup() {
  Serial.begin(115200);

  bleKeyboard.begin();
  bleKeyboard.releaseAll();
  leds.begin();

  delay(500);
  Serial.println("MPR121 HID keyboard start (BLE)");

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


  // Calibrate: sample 8 times, use average as idle baseline
  Serial.println("Calibrating... keep hands off!");
  delay(500);
  uint32_t sum[24] = {0};
  for (int s = 0; s < 8; s++) {
    delay(50);
    for (uint8_t i = 0; i < 12; i++) sum[i] += mpr1.filteredData(i);
    for (uint8_t i = 0; i < 12; i++) sum[12 + i] += mpr2.filteredData(i);
  }
  // Threshold = avg * 0.9
  for (uint8_t i = 0; i < 24; i++) {
    int avg = sum[i] / 8;
    int t = avg / 10.0 * 9;
    btnbaseline[i] = (t < 0) ? 0 : (uint8_t)t;
  }
  Serial.print("Idle avg & Thresholds: ");
  for (uint8_t i = 0; i < 24; i++) {
    Serial.print(sum[i] / 8); Serial.print(">"); Serial.print(btnbaseline[i]);
    if (i == 11) Serial.print("|"); else if (i < 23) Serial.print(" ");
  }
  Serial.println();
}

inline void readTouch(uint32_t &curTouched) {
  curTouched = 0;
  for (uint8_t i = 0; i < 12; i++) {
    if (mpr1.filteredData(i) < btnbaseline[i]) curTouched |= (1UL << i);
  }
  for (uint8_t i = 0; i < 12; i++) {
    if (mpr2.filteredData(i) < btnbaseline[12 + i]) curTouched |= (1UL << (12 + i));
  }
}

void loop() {
  bool isConnected = bleKeyboard.isConnected();

  // Read raw touch sensors
  uint32_t curRaw;
  readTouch(curRaw);

  // --- Debounce: 2 consecutive readings to confirm state ---
  // Keys touched in BOTH current and previous reading → definitely pressed
  uint32_t defPressed  = curRaw & prevRaw;
  // Keys untouched in BOTH readings → definitely released
  uint32_t defReleased = ~curRaw & ~prevRaw;
  // Keys in transition (raw changed this reading) → keep previous debounced state
  uint32_t curDebounced = defPressed | (prevDebounced & ~defReleased);

  // Edge detection on debounced state
  uint32_t justPressed  = curDebounced & ~prevDebounced;
  uint32_t justReleased = ~curDebounced & prevDebounced;

  // --- Send BLE events ---
  const uint32_t macroMask = (1UL << 17) | (1UL << 18) | (1UL << 19) | (1UL << 20);
  for (uint8_t i = 0; i < 24; i++) {
    uint8_t hid = hidmap[i];
    if (hid == 0) continue;
    if (justPressed  & (1UL << i)) bleKeyboard.pressRaw(hid);
    if (justReleased & (1UL << i)) bleKeyboard.releaseRaw(hid);
  }

  // --- Macro long press: all 4 for 2s = restart BLE ---
  bool allMacroNow = (curDebounced & macroMask) == macroMask;
  if (allMacroNow && !allMacroPressed) {
    allMacroStartTime = millis();
    allMacroPressed = true;
  } else if (!allMacroNow) {
    allMacroPressed = false;
    allMacroStartTime = 0;
  } else if (allMacroPressed && (millis() - allMacroStartTime >= LONG_PRESS_MS)) {
    Serial.println("Long press — restarting BLE!");
    ESP.restart();
    return;
  }

  // --- LEDs ---
  leds.setNumLock(bleKeyboard.leds & 0x01);
  uint8_t macroBits = (isConnected) ? ((curDebounced >> 17) & 0x0F) : 0;
  if (macroBits) {
    analogWrite(LED_MACRO_0, (macroBits & 0x01) ? 255 : 0);
    analogWrite(LED_MACRO_1, (macroBits & 0x02) ? 255 : 0);
    analogWrite(LED_MACRO_2, (macroBits & 0x04) ? 255 : 0);
    analogWrite(LED_MACRO_3, (macroBits & 0x08) ? 255 : 0);
  } else {
    leds.update(isConnected, false, 0);
  }

  // --- Housekeeping ---
  prevRaw = curRaw;
  prevDebounced = curDebounced;
  delay(3);  // ~5ms sensor cycle, yields to BLE task
  // Debug every 500ms
  static uint32_t lastDebug = 0;
  if (millis() - lastDebug > 500) {
    lastDebug = millis();
    // Raw values line
    Serial.print("raw: ");
    for (uint8_t i = 0; i < 12; i++) { Serial.print(mpr1.filteredData(i)); Serial.print(" "); }
    for (uint8_t i = 0; i < 12; i++) { Serial.print(mpr2.filteredData(i)); if (i < 11) Serial.print(" "); }
    Serial.println();
    // Touch state line
    Serial.print("touch: ");
    for (uint8_t i = 0; i < 24; i++) { Serial.print((curDebounced & (1UL << i)) ? '1' : '0'); if (i == 11) Serial.print('|'); }
    Serial.printf(" BLE:%s\n", isConnected ? "conn" : "adv");
  }
}
