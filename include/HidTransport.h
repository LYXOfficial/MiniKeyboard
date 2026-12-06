#pragma once

#include <stdint.h>
#include "SettingsStore.h"

class HidTransport {
public:
  virtual ~HidTransport() = default;

  virtual bool          begin()                         = 0;
  virtual void          task()                          = 0;
  virtual bool          isConnected() const             = 0;
  virtual void          pressRaw(uint8_t hidCode)       = 0;
  virtual void          releaseRaw(uint8_t hidCode)     = 0;
  virtual void          releaseAll()                    = 0;
  virtual uint8_t       getLedState() const             = 0;
  virtual void          setBatteryLevel(uint8_t pct)    = 0;
  virtual bool          hasBondedDevices() const        = 0;
  virtual void          clearBonds()                    = 0;
  virtual TransportMode mode() const                    = 0;
  virtual const char*   modeName() const                = 0;
};
