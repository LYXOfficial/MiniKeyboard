#include <Arduino.h>
#include <esp_sleep.h>

#include "BatteryMonitor.h"
#include "BleTransport.h"
#include "BoardConfig.h"
#include "HidTransport.h"
#include "KeyboardLEDs.h"
#include "SerialConsole.h"
#include "SettingsStore.h"
#include "SoftUsbTransport.h"
#include "TouchMatrix.h"

namespace {

constexpr uint32_t MACRO_BIT(uint8_t idx) {
  return 1UL << (BoardConfig::MACRO_START + idx);
}

constexpr uint32_t MASK_M1       = MACRO_BIT(0);
constexpr uint32_t MASK_M2       = MACRO_BIT(1);
constexpr uint32_t MASK_M3       = MACRO_BIT(2);
constexpr uint32_t MASK_M4       = MACRO_BIT(3);
constexpr uint32_t MASK_ALL_M    = MASK_M1 | MASK_M2 | MASK_M3 | MASK_M4;
constexpr uint32_t MASK_MODE_SW  = MASK_M1 | MASK_M4;
constexpr uint32_t MASK_BAT_SHOW = MASK_M1 | MASK_M2;
constexpr uint32_t MASK_RECAL    = MASK_M2 | MASK_M3;

SettingsStore    gStore;
KeyboardSettings gSettings;
BatteryMonitor   gBattery;
TouchMatrix      gTouch;
KeyboardLEDs     gLeds;
SerialConsole    gConsole;

HidTransport*    gTransport = nullptr;
Stream*          gLogStream = nullptr;

// Touch gesture tracking
enum class GestureType : uint8_t {
  NONE = 0,
  CLEAR_BONDS,
  MODE_SWITCH,
  RECALIBRATE,
  SHOW_BATTERY,
};

GestureType gActiveGesture   = GestureType::NONE;
uint32_t    gGestureStartMs  = 0;
bool        gGestureConsumed = false;

// Physical BOOT button (IO9) tracking
bool     gBootDown        = false;
uint32_t gBootPressMs     = 0;
bool     gBootHandledLong = false;

// Alternating multi-key chord repeat (67676767...) for numpad keys 1..16
uint8_t  gChordKeys[8]     = {0};
uint8_t  gChordLen         = 0;
uint32_t gChordStartMs     = 0;
bool     gChordActive      = false;
uint8_t  gChordNextIdx     = 0;
uint32_t gChordLastStepMs  = 0;
uint8_t  gChordTappedHid   = 0;
uint32_t gChordTapUntilMs  = 0;

bool isRepeatableNumpadKey(uint8_t idx) {
  // Keys 1..16 (numpad digits/operators; exclude 0=NumLock and 17..20=Macros)
  return idx >= 1 && idx < BoardConfig::MACRO_START;
}

void resetChordState() {
  if (gChordTappedHid != 0 && gTransport != nullptr) {
    gTransport->releaseRaw(gChordTappedHid);
  }
  gChordLen       = 0;
  gChordActive    = false;
  gChordNextIdx   = 0;
  gChordTappedHid = 0;
}

void updateChordRepeat(const TouchScanResult& scan, uint32_t nowMs) {
  if (!gSettings.chordRepeat || scan.palmRejected) {
    if (gChordActive || gChordTappedHid != 0) {
      resetChordState();
    }
    return;
  }

  // Release any momentary chord tap after 15ms
  if (gChordTappedHid != 0 && static_cast<int32_t>(nowMs - gChordTapUntilMs) >= 0) {
    gTransport->releaseRaw(gChordTappedHid);
    gChordTappedHid = 0;
  }

  // Remove released keys from ordered chord list
  for (uint8_t i = 0; i < gChordLen; ) {
    uint8_t k = gChordKeys[i];
    if ((scan.held & (1UL << k)) == 0) {
      for (uint8_t j = i; j + 1 < gChordLen; ++j) {
        gChordKeys[j] = gChordKeys[j + 1];
      }
      gChordLen--;
      if (gChordNextIdx > i) gChordNextIdx--;
    } else {
      ++i;
    }
  }

  // Append newly pressed repeatable numpad keys in press order
  for (uint8_t i = 1; i < BoardConfig::MACRO_START; ++i) {
    if ((scan.justPressed & (1UL << i)) && isRepeatableNumpadKey(i)) {
      bool exists = false;
      for (uint8_t j = 0; j < gChordLen; ++j) {
        if (gChordKeys[j] == i) { exists = true; break; }
      }
      if (!exists && gChordLen < sizeof(gChordKeys)) {
        gChordKeys[gChordLen++] = i;
        if (gChordLen == 2) {
          gChordStartMs = nowMs;
          gChordActive  = false;
          gChordNextIdx = 0;
        }
      }
    }
  }

  if (gChordLen < 2) {
    gChordActive  = false;
    gChordNextIdx = 0;
    return;
  }

  // Activate alternating repeat before OS single-key auto-repeat kicks in
  if (!gChordActive) {
    if (nowMs - gChordStartMs >= BoardConfig::CHORD_REPEAT_DELAY_MS) {
      gChordActive     = true;
      gChordLastStepMs = nowMs - BoardConfig::CHORD_REPEAT_INTERVAL_MS;
      gChordNextIdx    = 0;
      // Release statically held chord keys so OS stops single-key repeating
      for (uint8_t i = 0; i < gChordLen; ++i) {
        uint8_t hid = BoardConfig::HID_KEYMAP[gChordKeys[i]];
        if (hid != BoardConfig::KEY_NONE) {
          gTransport->releaseRaw(hid);
        }
      }
    }
    return;
  }

  // Emit next key in round-robin order (6 -> 7 -> 6 -> 7 ...)
  if (gChordTappedHid == 0 &&
      (nowMs - gChordLastStepMs) >= BoardConfig::CHORD_REPEAT_INTERVAL_MS) {
    gChordLastStepMs = nowMs;
    if (gChordNextIdx >= gChordLen) gChordNextIdx = 0;
    uint8_t hid = BoardConfig::HID_KEYMAP[gChordKeys[gChordNextIdx]];
    gChordNextIdx = static_cast<uint8_t>((gChordNextIdx + 1) % gChordLen);
    if (hid != BoardConfig::KEY_NONE) {
      gTransport->pressRaw(hid);
      gChordTappedHid  = hid;
      gChordTapUntilMs = nowMs + 15;
    }
  }
}

void enterBatteryShutdown() {
  if (gTransport != nullptr) {
    gTransport->releaseAll();
  }
  if (gLogStream != nullptr) {
    gLogStream->printf("Battery critically low (%u mV) — entering deep sleep!\n",
                       gBattery.getVoltageMv());
    delay(40);
  }
  gLeds.showShutdownFeedback();
  esp_deep_sleep_start();
}

void switchModeAndReboot(TransportMode nextMode) {
  if (gTransport != nullptr) {
    gTransport->releaseAll();
  }
  gStore.saveMode(nextMode);
  gLeds.showModeSwitchFeedback(nextMode);
  if (nextMode == TransportMode::BLE) {
    SoftUsbTransport::restoreHardwareUsbCdc(BoardConfig::PIN_USB_DP,
                                            BoardConfig::PIN_USB_DM,
                                            BoardConfig::PIN_USB_PULLUP);
  }
  delay(80);
  ESP.restart();
}

void performRecalibration() {
  if (gTransport != nullptr) {
    gTransport->releaseAll();
  }
  gLeds.showCalibrating(true);
  delay(800);  // Give user a moment to lift fingers off pads
  gTouch.calibrate();
  gLeds.showCalibrating(false);
  gLeds.showActionConfirm(2);
  if (gLogStream != nullptr) {
    gLogStream->println(F("Calibration complete."));
  }
}

void performClearBonds() {
  if (gTransport == nullptr) return;
  gTransport->releaseAll();
  if (gTransport->mode() == TransportMode::BLE) {
    gTransport->clearBonds();
    gLeds.showActionConfirm(4);
    if (gLogStream != nullptr) {
      gLogStream->println(F("BLE bonds cleared; advertising for new pairing."));
    }
  } else {
    // In USB mode, clearing bonds switches back to BLE pairing mode
    switchModeAndReboot(TransportMode::BLE);
  }
}

void handleTouchGestures(uint32_t heldMask, uint32_t nowMs) {
  uint32_t macroHeld = heldMask & MASK_ALL_M;

  GestureType candidate = GestureType::NONE;
  uint32_t    targetMs  = 0;

  if (macroHeld == MASK_ALL_M) {
    candidate = GestureType::CLEAR_BONDS;
    targetMs  = BoardConfig::GESTURE_CLEAR_BONDS_MS;
  } else if (macroHeld == MASK_MODE_SW) {
    candidate = GestureType::MODE_SWITCH;
    targetMs  = BoardConfig::GESTURE_MODE_SWITCH_MS;
  } else if (macroHeld == MASK_RECAL) {
    candidate = GestureType::RECALIBRATE;
    targetMs  = BoardConfig::GESTURE_RECALIBRATE_MS;
  } else if (macroHeld == MASK_BAT_SHOW) {
    candidate = GestureType::SHOW_BATTERY;
    targetMs  = BoardConfig::GESTURE_BATTERY_MS;
  }

  if (candidate == GestureType::NONE) {
    gActiveGesture   = GestureType::NONE;
    gGestureConsumed = false;
    return;
  }

  if (candidate != gActiveGesture) {
    gActiveGesture   = candidate;
    gGestureStartMs  = nowMs;
    gGestureConsumed = false;
  }

  if (gGestureConsumed) return;

  uint32_t elapsed = nowMs - gGestureStartMs;
  if (elapsed >= 350 && elapsed < targetMs) {
    uint8_t bars = static_cast<uint8_t>(1 + ((elapsed - 350) * 3) / (targetMs - 350));
    if (bars > 4) bars = 4;
    gLeds.setHoldProgress(bars);
  } else if (elapsed >= targetMs) {
    gGestureConsumed = true;
    gLeds.setHoldProgress(0);
    gTransport->releaseAll();

    switch (candidate) {
      case GestureType::CLEAR_BONDS:
        performClearBonds();
        break;
      case GestureType::MODE_SWITCH: {
        TransportMode next = (gSettings.mode == TransportMode::BLE)
                                 ? TransportMode::USB
                                 : TransportMode::BLE;
        switchModeAndReboot(next);
        break;
      }
      case GestureType::RECALIBRATE:
        performRecalibration();
        break;
      case GestureType::SHOW_BATTERY:
        gBattery.sampleNow();
        gTransport->setBatteryLevel(gBattery.getPercent());
        gLeds.showBatteryGauge(gBattery.getPercent());
        break;
      case GestureType::NONE:
        break;
    }
  }
}

void handleBootButton(uint32_t nowMs) {
  bool pressed = (digitalRead(BoardConfig::PIN_BOOT_BTN) == LOW);

  if (pressed && !gBootDown) {
    gBootDown        = true;
    gBootPressMs     = nowMs;
    gBootHandledLong = false;
    return;
  }

  if (pressed && gBootDown && !gBootHandledLong) {
    uint32_t held = nowMs - gBootPressMs;
    if (held >= BoardConfig::BOOT_BTN_CLEAR_BONDS_MS) {
      gBootHandledLong = true;
      gLeds.setHoldProgress(0);
      performClearBonds();
    } else if (held >= BoardConfig::BOOT_BTN_LONG_PRESS_MS) {
      // Visual warning that keeping it held until 5s clears bonds, releasing now switches mode
      gLeds.setHoldProgress(5);
    } else if (held >= 350) {
      uint8_t bars = static_cast<uint8_t>(
          1 + ((held - 350) * 3) / (BoardConfig::BOOT_BTN_LONG_PRESS_MS - 350));
      if (bars > 4) bars = 4;
      gLeds.setHoldProgress(bars);
    }
    return;
  }

  if (!pressed && gBootDown) {
    uint32_t held = nowMs - gBootPressMs;
    gBootDown = false;
    gLeds.setHoldProgress(0);

    if (!gBootHandledLong) {
      if (held >= BoardConfig::BOOT_BTN_LONG_PRESS_MS) {
        TransportMode next = (gSettings.mode == TransportMode::BLE)
                                 ? TransportMode::USB
                                 : TransportMode::BLE;
        switchModeAndReboot(next);
      } else if (held >= 50) {
        // Short click -> show 4-LED battery gauge
        gBattery.sampleNow();
        gTransport->setBatteryLevel(gBattery.getPercent());
        gLeds.showBatteryGauge(gBattery.getPercent());
      }
    }
  }
}

}  // namespace

void setup() {
  pinMode(BoardConfig::PIN_BOOT_BTN, INPUT_PULLUP);

  gStore.begin();
  gSettings = gStore.load();

  // Route logs/CLI to USB-CDC in BLE mode, or UART0 (U4/U5 header) in SoftUSB mode
  // so USB-CDC never blocks when SoftUSB reclaims GPIO18/19.
  if (gSettings.mode == TransportMode::BLE) {
    SoftUsbTransport::restoreHardwareUsbCdc(BoardConfig::PIN_USB_DP,
                                            BoardConfig::PIN_USB_DM,
                                            BoardConfig::PIN_USB_PULLUP);
    Serial.begin(115200);
    gLogStream = &Serial;
  } else {
    Serial0.begin(115200);
    gLogStream = &Serial0;
  }

  gLeds.begin(gSettings.mode);
  gBattery.begin();

  // Calibrate MPR121 BEFORE attaching USB/BLE transport so SoftUSB immediately
  // enters loop() polling right after D- pull-up attach (never misses host reset).
  if (gLogStream != nullptr) {
    delay(200);
    gLogStream->printf("\n%s v%s starting in %s mode...\n",
                       BoardConfig::DEVICE_NAME,
                       BoardConfig::FIRMWARE_VERSION,
                       (gSettings.mode == TransportMode::USB) ? "USB" : "BLE");
    gLogStream->println(F("Calibrating touch electrodes... keep hands off!"));
  }

  gTouch.begin(gSettings.pressPct, gSettings.releasePct);

  // Instantiate & start active HID transport
  if (gSettings.mode == TransportMode::USB) {
    gTransport = new SoftUsbTransport(BoardConfig::PIN_USB_DP,
                                      BoardConfig::PIN_USB_DM,
                                      BoardConfig::PIN_USB_PULLUP);
  } else {
    gTransport = new BleTransport();
  }

  gTransport->begin();
  gTransport->setBatteryLevel(gBattery.getPercent());

  ConsoleCallbacks cbs;
  cbs.onSwitchMode   = switchModeAndReboot;
  cbs.onRecalibrate  = performRecalibration;
  cbs.onClearBonds   = performClearBonds;
  cbs.onFactoryReset = []() {
    gStore.resetDefaults();
    delay(80);
    ESP.restart();
  };

  gConsole.begin(gLogStream, &gStore, &gSettings, &gTouch, &gBattery, &gLeds, gTransport, cbs);
  gConsole.printStatus();

  // Show offline 4-LED battery gauge briefly on every boot
  gLeds.showBatteryGauge(gBattery.getPercent(), 1800);
}

void loop() {
  const uint32_t nowMs = millis();

  // 1. Poll transport housekeeping (IRAM USB window in SoftUSB mode)
  gTransport->task();

  // 2. Scan capacitive touch sensors (hysteresis + asymmetric debounce + palm reject)
  TouchScanResult scan = gTouch.scan(nowMs);
  gLeds.setPalmRejected(scan.palmRejected);

  if (scan.autoRecalibrated) {
    gTransport->releaseAll();
    resetChordState();
    gLeds.showActionConfirm(2);
    if (gLogStream != nullptr) {
      gLogStream->println(F("Auto-recalibrated after sustained pad collapse."));
    }
  }

  // 3. Emit HID press/release events (suppressed cleanly during palm rejection)
  if (scan.palmRejected) {
    if (scan.justReleased != 0) {
      gTransport->releaseAll();
    }
    resetChordState();
  } else {
    for (uint8_t i = 0; i < BoardConfig::KEY_COUNT; ++i) {
      const uint8_t hid = BoardConfig::HID_KEYMAP[i];
      if (hid == BoardConfig::KEY_NONE) continue;
      const uint32_t bit = (1UL << i);
      if (scan.justPressed & bit)  gTransport->pressRaw(hid);
      if (scan.justReleased & bit) gTransport->releaseRaw(hid);
    }
    updateChordRepeat(scan, nowMs);
  }

  // 4. Process hold gestures & physical BOOT button
  gLeds.setHoldProgress(0);
  if (!scan.palmRejected) {
    handleTouchGestures(scan.held, nowMs);
  }
  handleBootButton(nowMs);

  // 5. Periodic battery sampling, BLE Battery Service sync & over-discharge shutdown
  if (gBattery.update(nowMs)) {
    gTransport->setBatteryLevel(gBattery.getPercent());
  }
  if (gBattery.shouldShutdown(nowMs)) {
    enterBatteryShutdown();
  }

  // 6. Update NumLock & Macro LEDs
  const bool connected = gTransport->isConnected();
  gLeds.setNumLock((gTransport->getLedState() & 0x01) != 0);
  const uint8_t macroMask = static_cast<uint8_t>((scan.held >> BoardConfig::MACRO_START) & 0x0F);
  gLeds.update(nowMs, connected, gTransport->hasBondedDevices(), macroMask,
               gBattery.isLow(), gBattery.isCritical());

  // 7. Serial CLI & optional telemetry
  gConsole.poll();
  if (gSettings.debugLog) {
    static uint32_t lastDebugMs = 0;
    if (nowMs - lastDebugMs >= 500) {
      lastDebugMs = nowMs;
      gConsole.printDebugTelemetry(scan.held);
    }
  }

  // Yield briefly (in USB mode, yield only periodically so bus polling stays near 100%)
  if (gSettings.mode == TransportMode::USB) {
    static uint8_t usbYieldDiv = 0;
    if (++usbYieldDiv >= 10) {
      usbYieldDiv = 0;
      delay(1);
    }
  } else {
    delay(3);
  }
}
