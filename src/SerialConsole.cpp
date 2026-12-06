#include "SerialConsole.h"

#include <stdlib.h>
#include <string.h>
#include "BoardConfig.h"
#include "SoftUsbTransport.h"

void SerialConsole::begin(Stream* stream, SettingsStore* store, KeyboardSettings* settings,
                          TouchMatrix* touch, BatteryMonitor* battery, KeyboardLEDs* leds,
                          HidTransport* transport, ConsoleCallbacks callbacks) {
  _io        = stream;
  _store     = store;
  _settings  = settings;
  _touch     = touch;
  _battery   = battery;
  _leds      = leds;
  _transport = transport;
  _cb        = callbacks;
  _pos       = 0;
}

void SerialConsole::poll() {
  if (_io == nullptr) return;
  while (_io->available() > 0) {
    char c = static_cast<char>(_io->read());
    if (c == '\r') continue;
    if (c == '\n') {
      _buf[_pos] = '\0';
      if (_pos > 0) {
        handleCommand(_buf);
      }
      _pos = 0;
    } else if (_pos < sizeof(_buf) - 1) {
      _buf[_pos++] = c;
    }
  }
}

void SerialConsole::printHelp() {
  _io->println(F("\n=== AriaKeyboard CLI ==="));
  _io->println(F("  help                   - Show this help"));
  _io->println(F("  status                 - Show mode, connection, battery & touch status"));
  _io->println(F("  mode ble | mode usb    - Switch transport mode & reboot"));
  _io->println(F("  cal                    - Recalibrate touch baseline (hands off!)"));
  _io->println(F("  sens <press> <release> - Set hysteresis % (e.g. 'sens 84 89')"));
  _io->println(F("  chord on | chord off   - Toggle alternating multi-key repeat (676767...)"));
  _io->println(F("  bat                    - Sample battery voltage & show LED gauge"));
  _io->println(F("  usbdiag                - Dump last SoftUSB RTC packet trace"));
  _io->println(F("  debug on | debug off   - Toggle 500ms live touch debug output"));
  _io->println(F("  unpair                 - Clear BLE bonds & restart advertising"));
  _io->println(F("  reset                  - Reset NVS settings to defaults & reboot"));
}

void SerialConsole::printStatus() {
  if (_io == nullptr) return;
  _io->printf("\n=== %s v%s ===\n", BoardConfig::DEVICE_NAME, BoardConfig::FIRMWARE_VERSION);
  _io->printf("Mode:        %s (%s)\n", _transport->modeName(),
              _transport->isConnected() ? "CONNECTED" : "WAITING");
  if (_transport->mode() == TransportMode::BLE) {
    _io->printf("BLE Bonds:   %s\n", _transport->hasBondedDevices() ? "yes" : "none");
  } else {
    auto* usb = static_cast<SoftUsbTransport*>(_transport);
    _io->printf("USB Pullup:  %s\n",
                usb->usingExternalPullup() ? "External 1.5k (IO10)" : "Internal ~1.4k (PHY)");
    _io->printf("USB Stats:   addr=%u pkts=%lu setups=%lu resets=%lu\n",
                usb->usbAddress(),
                static_cast<unsigned long>(usb->packetCount()),
                static_cast<unsigned long>(usb->setupCount()),
                static_cast<unsigned long>(usb->resetCount()));
  }
  _io->printf("Host LEDs:   0x%02X (NumLock=%s)\n", _transport->getLedState(),
              (_transport->getLedState() & 0x01) ? "ON" : "OFF");
  _io->printf("Battery:     %u%% (%u mV, ADC=%u mV)%s\n", _battery->getPercent(),
              _battery->getVoltageMv(), _battery->getAdcMv(),
              _battery->isLow() ? " [LOW]" : "");
  _io->printf("MPR121:      0x5A=%s, 0x5B=%s\n",
              _touch->mpr1Ready() ? "OK" : "ERR",
              _touch->mpr2Ready() ? "OK" : "ERR");
  _io->printf("Sensitivity: press=%u%% release=%u%% | chord=%s | debug=%s\n",
              _touch->pressPct(), _touch->releasePct(),
              _settings->chordRepeat ? "on" : "off",
              _settings->debugLog ? "on" : "off");
  _io->print(F("Baselines:   "));
  for (uint8_t i = 0; i < BoardConfig::KEY_COUNT; ++i) {
    _io->printf("%.1f", _touch->baseline(i));
    if (i == 11) _io->print(F(" | "));
    else if (i < BoardConfig::KEY_COUNT - 1) _io->print(' ');
  }
  _io->println();
}

void SerialConsole::printDebugTelemetry(uint32_t heldMask) {
  if (_io == nullptr) return;
  _io->print(F("raw: "));
  for (uint8_t i = 0; i < BoardConfig::KEY_COUNT; ++i) {
    _io->print(_touch->rawValue(i));
    if (i == 11) _io->print(F(" | "));
    else if (i < BoardConfig::KEY_COUNT - 1) _io->print(' ');
  }
  _io->println();

  _io->print(F("key: "));
  for (uint8_t i = 0; i < BoardConfig::KEY_COUNT; ++i) {
    _io->print((heldMask & (1UL << i)) ? '1' : '0');
    if (i == 11) _io->print('|');
  }
  _io->printf(" %s:%s NL:%d BAT:%u%%(%umV)\n",
              _transport->modeName(),
              _transport->isConnected() ? "conn" : "wait",
              (_transport->getLedState() & 0x01) ? 1 : 0,
              _battery->getPercent(),
              _battery->getVoltageMv());
}

void SerialConsole::handleCommand(const char* line) {
  while (*line == ' ') ++line;
  if (*line == '\0') return;

  if (strcmp(line, "help") == 0 || strcmp(line, "?") == 0) {
    printHelp();
  } else if (strcmp(line, "status") == 0) {
    printStatus();
  } else if (strcmp(line, "mode ble") == 0) {
    _io->println(F("Switching to BLE mode and rebooting..."));
    if (_cb.onSwitchMode) _cb.onSwitchMode(TransportMode::BLE);
  } else if (strcmp(line, "mode usb") == 0) {
    _io->println(F("Switching to SoftUSB mode and rebooting..."));
    if (_cb.onSwitchMode) _cb.onSwitchMode(TransportMode::USB);
  } else if (strcmp(line, "cal") == 0) {
    _io->println(F("Recalibrating in 800ms — keep hands off!"));
    if (_cb.onRecalibrate) _cb.onRecalibrate();
  } else if (strncmp(line, "sens ", 5) == 0) {
    int p = 0, r = 0;
    if (sscanf(line + 5, "%d %d", &p, &r) == 2 && p >= 50 && p <= 97 && r > p && r <= 99) {
      _settings->pressPct   = static_cast<uint8_t>(p);
      _settings->releasePct = static_cast<uint8_t>(r);
      _touch->setSensitivity(_settings->pressPct, _settings->releasePct);
      _store->saveSensitivity(_settings->pressPct, _settings->releasePct);
      _io->printf("Saved sensitivity: press=%u%% release=%u%%\n", p, r);
    } else {
      _io->println(F("Invalid values. Usage: sens <50..97> <press+1..99> (e.g. sens 88 93)"));
    }
  } else if (strcmp(line, "chord on") == 0) {
    _settings->chordRepeat = true;
    _store->saveChordRepeat(true);
    _io->println(F("Alternating chord repeat ON (676767...)"));
  } else if (strcmp(line, "chord off") == 0) {
    _settings->chordRepeat = false;
    _store->saveChordRepeat(false);
    _io->println(F("Alternating chord repeat OFF"));
  } else if (strcmp(line, "bat") == 0) {
    _battery->sampleNow();
    _transport->setBatteryLevel(_battery->getPercent());
    _leds->showBatteryGauge(_battery->getPercent());
    _io->printf("Battery: %u%% (%u mV, ADC=%u mV)\n",
                _battery->getPercent(), _battery->getVoltageMv(), _battery->getAdcMv());
  } else if (strcmp(line, "usbdiag") == 0) {
    SoftUsbTransport::dumpLastRtcDiag(_io);
  } else if (strcmp(line, "debug on") == 0) {
    _settings->debugLog = true;
    _store->saveDebugLog(true);
    _io->println(F("Debug telemetry ON"));
  } else if (strcmp(line, "debug off") == 0) {
    _settings->debugLog = false;
    _store->saveDebugLog(false);
    _io->println(F("Debug telemetry OFF"));
  } else if (strcmp(line, "unpair") == 0) {
    _io->println(F("Clearing BLE bonds..."));
    if (_cb.onClearBonds) _cb.onClearBonds();
  } else if (strcmp(line, "reset") == 0) {
    _io->println(F("Resetting NVS settings and rebooting..."));
    if (_cb.onFactoryReset) _cb.onFactoryReset();
  } else {
    _io->printf("Unknown command: '%s' (type 'help')\n", line);
  }
}
