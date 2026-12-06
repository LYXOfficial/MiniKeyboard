#pragma once

#include <BleKeyboard.h>
#include "HidTransport.h"

class BleTransport : public HidTransport {
public:
  BleTransport();

  bool          begin() override;
  void          task() override {}
  bool          isConnected() const override;
  void          pressRaw(uint8_t hidCode) override;
  void          releaseRaw(uint8_t hidCode) override;
  void          releaseAll() override;
  uint8_t       getLedState() const override;
  void          setBatteryLevel(uint8_t pct) override;
  bool          hasBondedDevices() const override;
  void          clearBonds() override;
  TransportMode mode() const override { return TransportMode::BLE; }
  const char*   modeName() const override { return "BLE"; }

private:
  mutable BleKeyboard _ble;
};
