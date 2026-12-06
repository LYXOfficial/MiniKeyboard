#pragma once

#include <Arduino.h>
#include <stdint.h>

namespace BoardConfig {

// ============================================================================
// Device Identity
// ============================================================================
constexpr const char* DEVICE_NAME         = "AriaKeyboard";
constexpr const char* DEVICE_MANUFACTURER = "Aria";
constexpr const char* FIRMWARE_VERSION    = "2.0.0";

// ============================================================================
// GPIO Pinout (verified against EasyEDA Pro Schematic V1.0)
// ============================================================================
constexpr uint8_t PIN_BAT_ADC     = 0;   // IO0  -> R11(100k)/R12(100k) + C5(100nF)
constexpr uint8_t PIN_I2C_SCL     = 1;   // IO1  -> MPR121 SCL (4.7k pull-up)
constexpr uint8_t PIN_I2C_SDA     = 2;   // IO2  -> MPR121 SDA (4.7k pull-up)
constexpr uint8_t PIN_LED_NUMLOCK = 3;   // IO3  -> LEDNL (1k series resistor)
constexpr uint8_t PIN_LED_MACRO_0 = 4;   // IO4  -> LED1  (Macro 1)
constexpr uint8_t PIN_LED_MACRO_1 = 5;   // IO5  -> LED2  (Macro 2)
constexpr uint8_t PIN_LED_MACRO_2 = 6;   // IO6  -> LED3  (Macro 3)
constexpr uint8_t PIN_LED_MACRO_3 = 7;   // IO7  -> LED4  (Macro 4)
constexpr uint8_t PIN_BOOT_BTN    = 9;   // IO9  -> Tactile BOOT switch (active LOW, 10k pull-up)
constexpr uint8_t PIN_USB_PULLUP  = 10;  // IO10 -> Optional switchable 1.5k pull-up to USB_D-
constexpr uint8_t PIN_USB_DM      = 18;  // IO18 -> USB_D-
constexpr uint8_t PIN_USB_DP      = 19;  // IO19 -> USB_D+

// ============================================================================
// I2C & MPR121 Touch Controllers
// ============================================================================
constexpr uint32_t I2C_CLOCK_HZ   = 400000;
constexpr uint8_t  MPR121_ADDR_1  = 0x5A;  // U1 (ADDR -> GND, electrodes 0..11)
constexpr uint8_t  MPR121_ADDR_2  = 0x5B;  // U7 (ADDR -> VCC, electrodes 12..23)
constexpr uint8_t  KEY_COUNT      = 24;
constexpr uint8_t  MACRO_START    = 17;
constexpr uint8_t  MACRO_COUNT    = 4;

// ============================================================================
// Battery Divider Constants (R11 = 100k to VBAT, R12 = 100k to GND)
// ============================================================================
constexpr float   BAT_R_TOP_KOHM         = 100.0f;
constexpr float   BAT_R_BOTTOM_KOHM      = 100.0f;
constexpr float   BAT_DIVIDER_RATIO      = (BAT_R_TOP_KOHM + BAT_R_BOTTOM_KOHM) / BAT_R_BOTTOM_KOHM;
constexpr float   BAT_CALIBRATION_FACTOR = 1.00f;  // Fine-tune if resistor tolerance causes slight offset
constexpr uint8_t BAT_LOW_THRESHOLD_PCT  = 15;

// ============================================================================
// Default Touch Sensitivity & Timing
// ============================================================================
constexpr uint8_t  DEFAULT_PRESS_PCT         = 91;    // Pressed when value < baseline * 91% (high-SNR auto-config)
constexpr uint8_t  DEFAULT_RELEASE_PCT       = 95;    // Released when value > baseline * 95% (wide anti-jitter deadband)
constexpr uint8_t  PALM_RAW_NUMPAD_KEYS      = 4;     // Pre-debounce surge >= 4 numpad keys -> instant palm block
constexpr uint8_t  PALM_HELD_NUMPAD_KEYS     = 5;     // Held >= 5 numpad keys -> palm lockout
constexpr uint32_t PALM_RELEASE_COOLDOWN_MS  = 250;   // All keys idle for 250ms to unlock palm reject
constexpr uint32_t PALM_AUTO_RECAL_MS        = 6000;  // Sustained flat collapse -> auto recalibrate
constexpr uint32_t CHORD_REPEAT_DELAY_MS     = 260;   // Start alternating 676767... before OS single-key repeat
constexpr uint32_t CHORD_REPEAT_INTERVAL_MS  = 55;    // ~18 chars/sec alternating repeat
constexpr uint32_t GESTURE_MODE_SWITCH_MS    = 2000;  // Hold M1+M4 or BOOT button to switch BLE <-> USB
constexpr uint32_t GESTURE_BATTERY_MS        = 1000;  // Hold M1+M2 to show 4-LED battery gauge (works offline!)
constexpr uint32_t GESTURE_RECALIBRATE_MS    = 2000;  // Hold M2+M3 to recalibrate touch baseline
constexpr uint32_t GESTURE_CLEAR_BONDS_MS    = 3000;  // Hold M1+M2+M3+M4 to clear BLE bonds
constexpr uint32_t BOOT_BTN_LONG_PRESS_MS    = 2000;  // BOOT button hold for mode switch
constexpr uint32_t BOOT_BTN_CLEAR_BONDS_MS   = 5000;  // BOOT button hold for bond clear

// ============================================================================
// USB HID Usage IDs (Keyboard/Keypad Page 0x07)
// ============================================================================
constexpr uint8_t KEY_NONE        = 0x00;
constexpr uint8_t KEY_BACKSPACE   = 0x2A;
constexpr uint8_t KEY_NUM_LOCK    = 0x53;
constexpr uint8_t KEY_KP_DIVIDE   = 0x54;
constexpr uint8_t KEY_KP_MULTIPLY = 0x55;
constexpr uint8_t KEY_KP_SUBTRACT = 0x56;
constexpr uint8_t KEY_KP_ADD      = 0x57;
constexpr uint8_t KEY_KP_ENTER    = 0x58;
constexpr uint8_t KEY_KP_1        = 0x59;
constexpr uint8_t KEY_KP_2        = 0x5A;
constexpr uint8_t KEY_KP_3        = 0x5B;
constexpr uint8_t KEY_KP_4        = 0x5C;
constexpr uint8_t KEY_KP_5        = 0x5D;
constexpr uint8_t KEY_KP_6        = 0x5E;
constexpr uint8_t KEY_KP_7        = 0x5F;
constexpr uint8_t KEY_KP_8        = 0x60;
constexpr uint8_t KEY_KP_9        = 0x61;
constexpr uint8_t KEY_KP_0        = 0x62;
constexpr uint8_t KEY_KP_DECIMAL  = 0x63;
constexpr uint8_t KEY_F13         = 0x68;
constexpr uint8_t KEY_F14         = 0x69;
constexpr uint8_t KEY_F15         = 0x6A;
constexpr uint8_t KEY_F16         = 0x6B;

// Physical electrode index -> USB HID usage code
constexpr uint8_t HID_KEYMAP[KEY_COUNT] = {
    KEY_NUM_LOCK,     //  0: NumLock
    KEY_KP_DIVIDE,    //  1: /
    KEY_KP_MULTIPLY,  //  2: *
    KEY_BACKSPACE,    //  3: Backspace (top-right, replaced '-')
    KEY_KP_7,         //  4: 7
    KEY_KP_8,         //  5: 8
    KEY_KP_9,         //  6: 9
    KEY_KP_ADD,       //  7: +
    KEY_KP_4,         //  8: 4
    KEY_KP_5,         //  9: 5
    KEY_KP_6,         // 10: 6
    KEY_KP_1,         // 11: 1
    KEY_KP_2,         // 12: 2
    KEY_KP_3,         // 13: 3
    KEY_KP_ENTER,     // 14: Enter
    KEY_KP_0,         // 15: 0
    KEY_KP_DECIMAL,   // 16: .
    KEY_F13,          // 17: Macro 1
    KEY_F14,          // 18: Macro 2
    KEY_F15,          // 19: Macro 3
    KEY_F16,          // 20: Macro 4
    KEY_NONE,         // 21: unmapped
    KEY_NONE,         // 22: unmapped
    KEY_NONE          // 23: unmapped
};

}  // namespace BoardConfig
