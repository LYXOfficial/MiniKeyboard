#pragma once

#include <Arduino.h>
#include <functional>
#include "BatteryMonitor.h"
#include "HidTransport.h"
#include "KeyboardLEDs.h"
#include "SettingsStore.h"
#include "TouchMatrix.h"

struct ConsoleCallbacks {
  std::function<void(TransportMode)> onSwitchMode;
  std::function<void()>              onRecalibrate;
  std::function<void()>              onClearBonds;
  std::function<void()>              onFactoryReset;
};

class SerialConsole {
public:
  void begin(Stream* stream, SettingsStore* store, KeyboardSettings* settings,
             TouchMatrix* touch, BatteryMonitor* battery, KeyboardLEDs* leds,
             HidTransport* transport, ConsoleCallbacks callbacks);

  void poll();
  void printStatus();
  void printDebugTelemetry(uint32_t heldMask);

private:
  void handleCommand(const char* line);
  void printHelp();

  Stream*           _io        = nullptr;
  SettingsStore*    _store     = nullptr;
  KeyboardSettings* _settings  = nullptr;
  TouchMatrix*      _touch     = nullptr;
  BatteryMonitor*   _battery   = nullptr;
  KeyboardLEDs*     _leds      = nullptr;
  HidTransport*     _transport = nullptr;
  ConsoleCallbacks  _cb;

  char   _buf[64] = {0};
  size_t _pos     = 0;
};
