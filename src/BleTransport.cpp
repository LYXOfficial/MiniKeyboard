#include "BleTransport.h"

#include <Arduino.h>
#include "BoardConfig.h"
#include "sdkconfig.h"

#if defined(CONFIG_BT_NIMBLE_ENABLED)
#include <host/ble_hs.h>
#include <host/ble_store.h>
#elif defined(CONFIG_BLUEDROID_ENABLED)
#include <esp_gap_ble_api.h>
#endif

BleTransport::BleTransport()
    : _ble(BoardConfig::DEVICE_NAME, BoardConfig::DEVICE_MANUFACTURER, 100) {}

bool BleTransport::begin() {
  _ble.begin();
  _ble.releaseAll();
  return true;
}

bool BleTransport::isConnected() const {
  return _ble.isConnected();
}

void BleTransport::pressRaw(uint8_t hidCode) {
  if (hidCode == 0) return;
  _ble.pressRaw(hidCode);
}

void BleTransport::releaseRaw(uint8_t hidCode) {
  if (hidCode == 0) return;
  _ble.releaseRaw(hidCode);
}

void BleTransport::releaseAll() {
  _ble.releaseAll();
}

uint8_t BleTransport::getLedState() const {
  return _ble.leds;
}

void BleTransport::setBatteryLevel(uint8_t pct) {
  if (pct > 100) pct = 100;
  _ble.setBatteryLevel(pct);
}

bool BleTransport::hasBondedDevices() const {
#if defined(CONFIG_BT_NIMBLE_ENABLED)
  int count = 0;
  if (ble_store_util_count(BLE_STORE_OBJ_TYPE_PEER_SEC, &count) == 0) {
    return count > 0;
  }
  return false;
#elif defined(CONFIG_BLUEDROID_ENABLED)
  return esp_ble_get_bond_device_num() > 0;
#else
  return false;
#endif
}

void BleTransport::clearBonds() {
  _ble.releaseAll();
  _ble.disconnect();
  delay(80);
#if defined(CONFIG_BT_NIMBLE_ENABLED)
  ble_store_clear();
#elif defined(CONFIG_BLUEDROID_ENABLED)
  int count = esp_ble_get_bond_device_num();
  if (count > 0) {
    auto* list = static_cast<esp_ble_bond_dev_t*>(malloc(count * sizeof(esp_ble_bond_dev_t)));
    if (list != nullptr) {
      esp_ble_get_bond_device_list(&count, list);
      for (int i = 0; i < count; ++i) {
        esp_ble_remove_bond_device(list[i].bd_addr);
      }
      free(list);
    }
  }
#endif
  delay(50);
  _ble.restartAdvertising();
}
