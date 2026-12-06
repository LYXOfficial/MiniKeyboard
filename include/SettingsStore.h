#pragma once

#include <stdint.h>

enum class TransportMode : uint8_t {
  BLE = 0,
  USB = 1,
};

struct KeyboardSettings {
  TransportMode mode        = TransportMode::BLE;
  uint8_t       pressPct    = 91;
  uint8_t       releasePct  = 95;
  bool          chordRepeat = true;
  bool          debugLog    = false;
};

class SettingsStore {
public:
  bool begin();
  KeyboardSettings load() const;
  bool saveMode(TransportMode mode);
  bool saveSensitivity(uint8_t pressPct, uint8_t releasePct);
  bool saveChordRepeat(bool enabled);
  bool saveDebugLog(bool enabled);
  bool resetDefaults();

private:
  bool _initialized = false;
};
