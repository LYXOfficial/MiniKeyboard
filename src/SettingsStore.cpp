#include "SettingsStore.h"

#include <Preferences.h>
#include "BoardConfig.h"

namespace {
constexpr const char* NVS_NAMESPACE   = "ariakbd";
constexpr const char* KEY_MODE        = "mode";
constexpr const char* KEY_PRESS_PCT   = "press_pct";
constexpr const char* KEY_RELEASE_PCT = "rel_pct";
constexpr const char* KEY_CHORD_REP   = "chord_rep";
constexpr const char* KEY_DEBUG_LOG   = "dbg_log";
}  // namespace

bool SettingsStore::begin() {
  Preferences prefs;
  _initialized = prefs.begin(NVS_NAMESPACE, false);
  if (_initialized) {
    prefs.end();
  }
  return _initialized;
}

KeyboardSettings SettingsStore::load() const {
  KeyboardSettings s;
  s.mode        = TransportMode::BLE;
  s.pressPct    = BoardConfig::DEFAULT_PRESS_PCT;
  s.releasePct  = BoardConfig::DEFAULT_RELEASE_PCT;
  s.chordRepeat = true;
  s.debugLog    = false;

  if (!_initialized) {
    return s;
  }

  Preferences prefs;
  if (!prefs.begin(NVS_NAMESPACE, true)) {
    return s;
  }

  uint8_t rawMode = prefs.getUChar(KEY_MODE, static_cast<uint8_t>(TransportMode::BLE));
  s.mode = (rawMode == static_cast<uint8_t>(TransportMode::USB))
               ? TransportMode::USB
               : TransportMode::BLE;

  uint8_t p = prefs.getUChar(KEY_PRESS_PCT, BoardConfig::DEFAULT_PRESS_PCT);
  uint8_t r = prefs.getUChar(KEY_RELEASE_PCT, BoardConfig::DEFAULT_RELEASE_PCT);
  if (p >= 50 && p <= 97 && r > p && r <= 99) {
    s.pressPct   = p;
    s.releasePct = r;
  }

  s.chordRepeat = prefs.getBool(KEY_CHORD_REP, true);
  s.debugLog    = prefs.getBool(KEY_DEBUG_LOG, false);
  prefs.end();
  return s;
}

bool SettingsStore::saveMode(TransportMode mode) {
  Preferences prefs;
  if (!prefs.begin(NVS_NAMESPACE, false)) {
    return false;
  }
  size_t written = prefs.putUChar(KEY_MODE, static_cast<uint8_t>(mode));
  prefs.end();
  return written > 0;
}

bool SettingsStore::saveSensitivity(uint8_t pressPct, uint8_t releasePct) {
  if (pressPct < 50 || pressPct > 97 || releasePct <= pressPct || releasePct > 99) {
    return false;
  }
  Preferences prefs;
  if (!prefs.begin(NVS_NAMESPACE, false)) {
    return false;
  }
  bool ok = prefs.putUChar(KEY_PRESS_PCT, pressPct) > 0 &&
            prefs.putUChar(KEY_RELEASE_PCT, releasePct) > 0;
  prefs.end();
  return ok;
}

bool SettingsStore::saveChordRepeat(bool enabled) {
  Preferences prefs;
  if (!prefs.begin(NVS_NAMESPACE, false)) {
    return false;
  }
  size_t written = prefs.putBool(KEY_CHORD_REP, enabled);
  prefs.end();
  return written > 0;
}

bool SettingsStore::saveDebugLog(bool enabled) {
  Preferences prefs;
  if (!prefs.begin(NVS_NAMESPACE, false)) {
    return false;
  }
  size_t written = prefs.putBool(KEY_DEBUG_LOG, enabled);
  prefs.end();
  return written > 0;
}

bool SettingsStore::resetDefaults() {
  Preferences prefs;
  if (!prefs.begin(NVS_NAMESPACE, false)) {
    return false;
  }
  bool ok = prefs.clear();
  prefs.end();
  return ok;
}
