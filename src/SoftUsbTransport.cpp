#include "SoftUsbTransport.h"

#include <Arduino.h>
#include <string.h>

#include "driver/gpio.h"
#include "esp_cpu.h"
#include "esp_intr_alloc.h"
#include "esp_task_wdt.h"
#include "freertos/FreeRTOS.h"
#include "soc/gpio_struct.h"
#include "soc/usb_serial_jtag_struct.h"

namespace {

// USB PIDs (lower 4 bits = PID, upper 4 bits = bitwise complement)
constexpr uint8_t PID_OUT   = 0xE1;
constexpr uint8_t PID_IN    = 0x69;
constexpr uint8_t PID_SETUP = 0x2D;
constexpr uint8_t PID_DATA0 = 0xC3;
constexpr uint8_t PID_DATA1 = 0x4B;
constexpr uint8_t PID_ACK   = 0xD2;
constexpr uint8_t PID_NAK   = 0x5A;
constexpr uint8_t PID_STALL = 0x1E;

// USB Descriptor types
constexpr uint8_t DESC_DEVICE        = 0x01;
constexpr uint8_t DESC_CONFIGURATION = 0x02;
constexpr uint8_t DESC_STRING        = 0x03;
constexpr uint8_t DESC_HID           = 0x21;
constexpr uint8_t DESC_HID_REPORT    = 0x22;

// Timing at 160 MHz: 1 USB Low-Speed bit = 666.67 ns = 106.667 cycles
// Using 3-step fractional cadence (107, 107, 106 -> 320 cycles / 3 bits = 0.000% drift)
constexpr uint32_t BIT_CYCLES_NOM  = 107;
constexpr uint32_t HALF_BIT_CYCLES = 53;

// Encoded bus symbols for pre-encoded TX
constexpr uint8_t SYM_J   = 0;  // LS Idle: D+=0, D-=1
constexpr uint8_t SYM_K   = 1;  // LS Active: D+=1, D-=0
constexpr uint8_t SYM_SE0 = 2;  // End of Packet: D+=0, D-=0

// Packet handling bitmask returned by handleUsbPacket()
constexpr uint8_t PKT_NONE    = 0x00;
constexpr uint8_t PKT_EP0     = 0x01;
constexpr uint8_t PKT_EP1_NAK = 0x02;
constexpr uint8_t PKT_EP1_TX  = 0x04;

// ============================================================================
// USB Descriptors (kept in DRAM so IRAM ISR never stalls on Flash cache)
// ============================================================================
DRAM_ATTR static const uint8_t kDeviceDesc[] = {
    18,           // bLength
    DESC_DEVICE,  // bDescriptorType
    0x10, 0x01,   // bcdUSB 1.10
    0x00,         // bDeviceClass (per interface)
    0x00,         // bDeviceSubClass
    0x00,         // bDeviceProtocol
    8,            // bMaxPacketSize0 (Low-Speed mandatory = 8)
    0x09, 0x12,   // idVendor  (0x1209 pid.codes)
    0x1A, 0xA1,   // idProduct (0xA11A AriaKeyboard)
    0x00, 0x02,   // bcdDevice (2.00)
    1,            // iManufacturer
    2,            // iProduct
    3,            // iSerialNumber
    1             // bNumConfigurations
};

// Standard Boot+Extended Keyboard HID Report Descriptor (includes 5 LEDs + F13..F24)
DRAM_ATTR static const uint8_t kHidReportDesc[] = {
    0x05, 0x01,        // Usage Page (Generic Desktop)
    0x09, 0x06,        // Usage (Keyboard)
    0xA1, 0x01,        // Collection (Application)
    // Modifiers (8 bits)
    0x05, 0x07,        //   Usage Page (Keyboard/Keypad)
    0x19, 0xE0,        //   Usage Minimum (Left Control)
    0x29, 0xE7,        //   Usage Maximum (Right GUI)
    0x15, 0x00,        //   Logical Minimum (0)
    0x25, 0x01,        //   Logical Maximum (1)
    0x75, 0x01,        //   Report Size (1)
    0x95, 0x08,        //   Report Count (8)
    0x81, 0x02,        //   Input (Data, Var, Abs)
    // Reserved byte
    0x95, 0x01,        //   Report Count (1)
    0x75, 0x08,        //   Report Size (8)
    0x81, 0x01,        //   Input (Const)
    // LEDs (5 bits + 3 bits padding)
    0x95, 0x05,        //   Report Count (5)
    0x75, 0x01,        //   Report Size (1)
    0x05, 0x08,        //   Usage Page (LEDs)
    0x19, 0x01,        //   Usage Minimum (Num Lock)
    0x29, 0x05,        //   Usage Maximum (Kana)
    0x91, 0x02,        //   Output (Data, Var, Abs)
    0x95, 0x01,        //   Report Count (1)
    0x75, 0x03,        //   Report Size (3)
    0x91, 0x01,        //   Output (Const)
    // 6-key rollover array (extended up to 0xFF for F13-F24)
    0x95, 0x06,        //   Report Count (6)
    0x75, 0x08,        //   Report Size (8)
    0x15, 0x00,        //   Logical Minimum (0)
    0x26, 0xFF, 0x00,  //   Logical Maximum (255)
    0x05, 0x07,        //   Usage Page (Keyboard/Keypad)
    0x19, 0x00,        //   Usage Minimum (0)
    0x2A, 0xFF, 0x00,  //   Usage Maximum (255)
    0x81, 0x00,        //   Input (Data, Array)
    0xC0               // End Collection
};

DRAM_ATTR static const uint8_t kConfigDesc[] = {
    // Configuration Descriptor (9 bytes)
    9, DESC_CONFIGURATION,
    34, 0,       // wTotalLength = 9 + 9 + 9 + 7 = 34
    1,           // bNumInterfaces
    1,           // bConfigurationValue
    0,           // iConfiguration
    0x80,        // bmAttributes (Bus powered)
    50,          // bMaxPower (100 mA)

    // Interface Descriptor (9 bytes)
    9, 0x04,     // INTERFACE
    0,           // bInterfaceNumber
    0,           // bAlternateSetting
    1,           // bNumEndpoints
    0x03,        // bInterfaceClass (HID)
    0x01,        // bInterfaceSubClass (Boot Interface)
    0x01,        // bInterfaceProtocol (Keyboard)
    0,           // iInterface

    // HID Descriptor (9 bytes, offset 18 inside kConfigDesc)
    9, DESC_HID,
    0x11, 0x01,  // bcdHID 1.11
    0x00,        // bCountryCode
    1,           // bNumDescriptors
    DESC_HID_REPORT,
    sizeof(kHidReportDesc) & 0xFF, (sizeof(kHidReportDesc) >> 8) & 0xFF,

    // Endpoint Descriptor (7 bytes)
    7, 0x05,     // ENDPOINT
    0x81,        // bEndpointAddress (EP1 IN)
    0x03,        // bmAttributes (Interrupt)
    8, 0,        // wMaxPacketSize (8)
    16           // bInterval (16 ms: 62.5 Hz polling, gives 15ms quiet window for I2C!)
};

DRAM_ATTR static const uint8_t kStrLang[] = {4, DESC_STRING, 0x09, 0x04};
DRAM_ATTR static const uint8_t kStrMfg[]  = {10, DESC_STRING, 'A', 0, 'r', 0, 'i', 0, 'a', 0};
DRAM_ATTR static const uint8_t kStrProd[] = {
    26, DESC_STRING,
    'A', 0, 'r', 0, 'i', 0, 'a', 0, 'K', 0, 'e', 0, 'y', 0, 'b', 0, 'o', 0, 'a', 0, 'r', 0, 'd', 0
};
DRAM_ATTR static const uint8_t kStrSer[]  = {10, DESC_STRING, '0', 0, '0', 0, '0', 0, '1', 0};

// Precomputed reflected CRC-16/USB nibble table (poly 0xA001, DRAM-resident for speed)
DRAM_ATTR static const uint16_t kCrc16Nibble[16] = {
    0x0000, 0xCC01, 0xD801, 0x1400, 0xF001, 0x3C00, 0x2800, 0xE401,
    0xA001, 0x6C00, 0x7800, 0xB401, 0x5000, 0x9C01, 0x8801, 0x4400
};

// RTC-resident mini logic-analyzer log (survives ESP.restart() into BLE mode)
struct UsbTraceEntry {
  uint8_t len;
  uint8_t bytes[11];
};

struct UsbRtcDiag {
  uint32_t      magic;
  uint32_t      resets;
  uint32_t      rawPkts;
  uint32_t      crc5Bad;
  uint32_t      validPkts;
  uint32_t      setups;
  uint32_t      ep0Out;
  uint32_t      ledUpdates;
  uint32_t      ep1Nak;
  uint32_t      ep1Tx;
  uint32_t      ep1Ack;
  uint32_t      ep1NoAck;
  uint8_t       ep1LastHs;
  uint8_t       lastLed;
  uint8_t       extPullup;
  uint8_t       configured;
  uint8_t       addr;
  uint8_t       traceCount;
  UsbTraceEntry trace[16];
};

constexpr uint32_t USB_DIAG_MAGIC = 0x55534233UL;
RTC_NOINIT_ATTR static UsbRtcDiag gUsbDiag;

FORCE_INLINE_ATTR void logUsbTrace(const uint8_t* data, int len) {
  if (gUsbDiag.traceCount < 16) {
    UsbTraceEntry& e = gUsbDiag.trace[gUsbDiag.traceCount++];
    e.len = static_cast<uint8_t>(len > 11 ? 11 : len);
    for (uint8_t i = 0; i < e.len; ++i) {
      e.bytes[i] = data[i];
    }
  }
}

FORCE_INLINE_ATTR uint32_t readCycles() {
  return esp_cpu_get_cycle_count();
}

}  // namespace

SoftUsbTransport::SoftUsbTransport(uint8_t pinDp, uint8_t pinDm, uint8_t pinExtPullup)
    : _pinDp(pinDp),
      _pinDm(pinDm),
      _pinExtPullup(pinExtPullup),
      _dpMask(1UL << pinDp),
      _dmMask(1UL << pinDm),
      _busMask((1UL << pinDp) | (1UL << pinDm)) {}

bool SoftUsbTransport::detectExternalPullup() {
  // Disable internal USB PHY pull-ups while probing IO10 <-> D-
  USB_SERIAL_JTAG.conf0.pad_pull_override = 1;
  USB_SERIAL_JTAG.conf0.dp_pullup         = 0;
  USB_SERIAL_JTAG.conf0.dm_pullup         = 0;
  USB_SERIAL_JTAG.conf0.dp_pulldown       = 0;
  USB_SERIAL_JTAG.conf0.dm_pulldown       = 0;

  gpio_config_t outConf = {};
  outConf.pin_bit_mask  = (1ULL << _pinExtPullup);
  outConf.mode          = GPIO_MODE_OUTPUT;
  gpio_config(&outConf);

  // Probe 1: IO10 HIGH + D- weak internal pulldown (~45k) -> external 1.5k pulls D- HIGH
  gpio_set_level(static_cast<gpio_num_t>(_pinExtPullup), 1);
  gpio_set_direction(static_cast<gpio_num_t>(_pinDm), GPIO_MODE_INPUT);
  gpio_set_pull_mode(static_cast<gpio_num_t>(_pinDm), GPIO_PULLDOWN_ONLY);
  delayMicroseconds(300);
  int levelHigh = gpio_get_level(static_cast<gpio_num_t>(_pinDm));

  // Probe 2: IO10 LOW + D- weak internal pullup (~45k) -> external 1.5k pulls D- LOW
  gpio_set_level(static_cast<gpio_num_t>(_pinExtPullup), 0);
  gpio_set_pull_mode(static_cast<gpio_num_t>(_pinDm), GPIO_PULLUP_ONLY);
  delayMicroseconds(300);
  int levelLow = gpio_get_level(static_cast<gpio_num_t>(_pinDm));

  // Restore both pins floating
  gpio_set_pull_mode(static_cast<gpio_num_t>(_pinDm), GPIO_FLOATING);
  gpio_set_direction(static_cast<gpio_num_t>(_pinExtPullup), GPIO_MODE_INPUT);

  return (levelHigh == 1 && levelLow == 0);
}

void SoftUsbTransport::setPullupEnabled(bool enabled) {
  if (_usingExtPullup) {
    USB_SERIAL_JTAG.conf0.pad_pull_override = 1;
    USB_SERIAL_JTAG.conf0.dp_pullup         = 0;
    USB_SERIAL_JTAG.conf0.dm_pullup         = 0;
    if (enabled) {
      gpio_set_direction(static_cast<gpio_num_t>(_pinExtPullup), GPIO_MODE_OUTPUT);
      gpio_set_level(static_cast<gpio_num_t>(_pinExtPullup), 1);
    } else {
      gpio_set_direction(static_cast<gpio_num_t>(_pinExtPullup), GPIO_MODE_INPUT);
    }
  } else {
    // Use ESP32-C3's built-in ~1.4k USB PHY pull-up resistor on D-
    gpio_set_direction(static_cast<gpio_num_t>(_pinExtPullup), GPIO_MODE_INPUT);
    USB_SERIAL_JTAG.conf0.pad_pull_override = 1;
    USB_SERIAL_JTAG.conf0.dp_pullup         = 0;
    USB_SERIAL_JTAG.conf0.dp_pulldown       = 0;
    USB_SERIAL_JTAG.conf0.dm_pulldown       = 0;
    USB_SERIAL_JTAG.conf0.pullup_value      = 1;  // ~1.4 kOhm strong USB pull-up
    USB_SERIAL_JTAG.conf0.dm_pullup         = enabled ? 1 : 0;
  }
}

bool SoftUsbTransport::begin() {
  // 0. Disable FreeRTOS Task Watchdog in dedicated SoftUSB mode so tight bus polling
  // never triggers a 5-second IDLE0 TWDT reset.
  esp_task_wdt_deinit();

  // 1. Quiet & detach hardware USB Serial/JTAG from GPIO18/19
  USB_SERIAL_JTAG.int_ena.val         = 0;
  USB_SERIAL_JTAG.int_clr.val         = 0xFFFFFFFF;
  USB_SERIAL_JTAG.conf0.usb_pad_enable = 0;

  // 2. Reclaim GPIO18 (D-) and GPIO19 (D+) as clean GPIOs
  gpio_reset_pin(static_cast<gpio_num_t>(_pinDp));
  gpio_reset_pin(static_cast<gpio_num_t>(_pinDm));

  gpio_config_t ioConf = {};
  ioConf.pin_bit_mask  = (1ULL << _pinDp) | (1ULL << _pinDm);
  ioConf.mode          = GPIO_MODE_INPUT;
  ioConf.pull_up_en    = GPIO_PULLUP_DISABLE;
  ioConf.pull_down_en  = GPIO_PULLDOWN_DISABLE;
  ioConf.intr_type     = GPIO_INTR_DISABLE;
  gpio_config(&ioConf);
  // Moderate drive strength (10mA) reduces ringing on un-terminated D+/D- lines
  gpio_set_drive_capability(static_cast<gpio_num_t>(_pinDp), GPIO_DRIVE_CAP_1);
  gpio_set_drive_capability(static_cast<gpio_num_t>(_pinDm), GPIO_DRIVE_CAP_1);

  // 3. Auto-detect whether external 1.5k pull-up is wired between IO10 and D-
  _usingExtPullup = detectExternalPullup();

  // 4. Clean detach (SE0 with pull-up off for 60ms) so host forces fresh LS enumeration
  setPullupEnabled(false);
  GPIO.out_w1tc.val    = _busMask;
  GPIO.enable_w1ts.val = _busMask;
  delay(60);
  GPIO.enable_w1tc.val = _busMask;

  // 5. Reset protocol state & RTC trace
  handleBusReset();
  rebuildEp1Packets(_keyReport);
  memset(&gUsbDiag, 0, sizeof(gUsbDiag));
  gUsbDiag.magic     = USB_DIAG_MAGIC;
  gUsbDiag.extPullup = _usingExtPullup ? 1 : 0;

  // 6. Assert Low-Speed D- pull-up to attach device!
  setPullupEnabled(true);
  return true;
}

void SoftUsbTransport::restoreHardwareUsbCdc(uint8_t pinDp, uint8_t pinDm, uint8_t pinExtPullup) {
  // Only bounce the USB PHY if SoftUSB had overridden it (avoids dropping an already-active CDC port)
  if (!USB_SERIAL_JTAG.conf0.pad_pull_override && USB_SERIAL_JTAG.conf0.usb_pad_enable) {
    return;
  }

  gpio_set_direction(static_cast<gpio_num_t>(pinExtPullup), GPIO_MODE_INPUT);
  USB_SERIAL_JTAG.conf0.pad_pull_override = 1;
  USB_SERIAL_JTAG.conf0.dp_pullup         = 0;
  USB_SERIAL_JTAG.conf0.dm_pullup         = 0;
  USB_SERIAL_JTAG.conf0.dp_pulldown       = 0;
  USB_SERIAL_JTAG.conf0.dm_pulldown       = 0;
  USB_SERIAL_JTAG.conf0.usb_pad_enable    = 0;
  delay(60);

  gpio_reset_pin(static_cast<gpio_num_t>(pinDp));
  gpio_reset_pin(static_cast<gpio_num_t>(pinDm));
  USB_SERIAL_JTAG.conf0.pad_pull_override = 0;
  USB_SERIAL_JTAG.conf0.dp_pullup         = 1;
  USB_SERIAL_JTAG.conf0.dm_pullup         = 0;
  USB_SERIAL_JTAG.conf0.usb_pad_enable    = 1;
}

void SoftUsbTransport::dumpLastRtcDiag(Stream* out) {
  if (out == nullptr) return;
  if (gUsbDiag.magic != USB_DIAG_MAGIC) {
    out->println(F("No SoftUSB RTC trace recorded since last power-on."));
    return;
  }
  out->printf("\n=== Last SoftUSB RTC Trace ===\n");
  out->printf("pullup=%s resets=%lu rawPkts=%lu crc5Bad=%lu validPkts=%lu setups=%lu addr=%u cfg=%u\n",
              gUsbDiag.extPullup ? "ext-1.5k(IO10)" : "int-1.4k(PHY)",
              static_cast<unsigned long>(gUsbDiag.resets),
              static_cast<unsigned long>(gUsbDiag.rawPkts),
              static_cast<unsigned long>(gUsbDiag.crc5Bad),
              static_cast<unsigned long>(gUsbDiag.validPkts),
              static_cast<unsigned long>(gUsbDiag.setups),
              gUsbDiag.addr,
              gUsbDiag.configured);
  out->printf("EP0: setups=%lu out=%lu ledUpdates=%lu lastLed=0x%02X\n",
              static_cast<unsigned long>(gUsbDiag.setups),
              static_cast<unsigned long>(gUsbDiag.ep0Out),
              static_cast<unsigned long>(gUsbDiag.ledUpdates),
              gUsbDiag.lastLed);
  out->printf("EP1: nak=%lu tx=%lu ack=%lu noAck=%lu lastHs=0x%02X\n",
              static_cast<unsigned long>(gUsbDiag.ep1Nak),
              static_cast<unsigned long>(gUsbDiag.ep1Tx),
              static_cast<unsigned long>(gUsbDiag.ep1Ack),
              static_cast<unsigned long>(gUsbDiag.ep1NoAck),
              gUsbDiag.ep1LastHs);
  for (uint8_t i = 0; i < gUsbDiag.traceCount; ++i) {
    out->printf("  [%02u] len=%2u :", i, gUsbDiag.trace[i].len);
    for (uint8_t j = 0; j < gUsbDiag.trace[i].len; ++j) {
      out->printf(" %02X", gUsbDiag.trace[i].bytes[j]);
    }
    out->println();
  }
}

void IRAM_ATTR SoftUsbTransport::clearEp1Queue() {
  for (int i = 0; i < 8; ++i) _keyReport[i] = 0;
  _ep1QHead    = 0;
  _ep1QTail    = 0;
  _ep1QCount   = 0;
  _reportDirty = false;
}

void SoftUsbTransport::handleBusReset() {
  _address         = 0;
  _pendingAddress  = 0;
  _configured      = false;
  _ep0State        = Ep0State::IDLE;
  _ep0Toggle       = true;
  _ep0NeedZlp      = false;
  _ep0Len          = 0;
  _ep0Offset       = 0;
  _ep1Toggle       = false;
  _postConfigGrace = 0;
  _leds            = 0;
  clearEp1Queue();
}

void SoftUsbTransport::task() {
  // Phase-locked IRAM bus-polling window:
  // - When configured: waits up to 24ms for the next 16ms EP1 IN poll, keeps a brief EP0
  //   grace window after EP1 TX / SET_CONFIGURATION so host SET_REPORT (NumLock LED) is
  //   caught reliably, then returns so loop() runs I2C scan in the quiet window.
  // - During enumeration: 35ms idle window extended continuously while packets flow.
  const uint32_t windowMs = _configured ? 24 : 35;
  pollBusWindow(windowMs * 160000UL);
}

void IRAM_ATTR SoftUsbTransport::rebuildEp1Packets(const uint8_t* report) {
  uint8_t pkt[12];
  for (int i = 0; i < 8; ++i) pkt[1 + i] = report[i];
  uint16_t crc = crc16(report, 8);
  pkt[9]       = static_cast<uint8_t>(crc & 0xFF);
  pkt[10]      = static_cast<uint8_t>((crc >> 8) & 0xFF);

  pkt[0] = PID_DATA0;
  encodePacketSymbols(pkt, 11, _ep1Syms[0], &_ep1SymLen[0]);
  pkt[0] = PID_DATA1;
  encodePacketSymbols(pkt, 11, _ep1Syms[1], &_ep1SymLen[1]);
}

void SoftUsbTransport::enqueueEp1Report() {
  if (!_configured) {
    // Before configuration, keep only the latest report snapshot
    for (int i = 0; i < 8; ++i) _ep1Queue[0][i] = _keyReport[i];
    _ep1QHead  = 0;
    _ep1QTail  = 1;
    _ep1QCount = 1;
    rebuildEp1Packets(_ep1Queue[0]);
    _reportDirty = true;
    return;
  }

  if (_ep1QCount == 0) {
    for (int i = 0; i < 8; ++i) _ep1Queue[0][i] = _keyReport[i];
    _ep1QHead  = 0;
    _ep1QTail  = 1;
    _ep1QCount = 1;
    rebuildEp1Packets(_ep1Queue[0]);
    _reportDirty = true;
    return;
  }

  // Deduplicate against the newest queued report
  uint8_t lastIdx = static_cast<uint8_t>((_ep1QTail + EP1_QUEUE_SIZE - 1U) % EP1_QUEUE_SIZE);
  bool    same    = true;
  for (int i = 0; i < 8; ++i) {
    if (_ep1Queue[lastIdx][i] != _keyReport[i]) {
      same = false;
      break;
    }
  }
  if (same) return;

  if (_ep1QCount < EP1_QUEUE_SIZE) {
    for (int i = 0; i < 8; ++i) _ep1Queue[_ep1QTail][i] = _keyReport[i];
    _ep1QTail  = static_cast<uint8_t>((_ep1QTail + 1U) % EP1_QUEUE_SIZE);
    _ep1QCount = static_cast<uint8_t>(_ep1QCount + 1U);
  } else {
    // Queue full: coalesce into the newest pending slot while keeping head intact
    for (int i = 0; i < 8; ++i) _ep1Queue[lastIdx][i] = _keyReport[i];
  }
}

void SoftUsbTransport::pressRaw(uint8_t hidCode) {
  if (hidCode == 0) return;
  bool changed = false;
  if (hidCode >= 0xE0 && hidCode <= 0xE7) {
    _keyReport[0] |= static_cast<uint8_t>(1U << (hidCode - 0xE0));
    changed = true;
  } else {
    bool found = false;
    for (int i = 2; i < 8; ++i) {
      if (_keyReport[i] == hidCode) {
        found = true;
        break;
      }
    }
    if (!found) {
      for (int i = 2; i < 8; ++i) {
        if (_keyReport[i] == 0) {
          _keyReport[i] = hidCode;
          changed       = true;
          break;
        }
      }
    }
  }
  if (changed) {
    enqueueEp1Report();
  }
}

void SoftUsbTransport::releaseRaw(uint8_t hidCode) {
  if (hidCode == 0) return;
  bool changed = false;
  if (hidCode >= 0xE0 && hidCode <= 0xE7) {
    uint8_t mask = static_cast<uint8_t>(1U << (hidCode - 0xE0));
    if (_keyReport[0] & mask) {
      _keyReport[0] &= static_cast<uint8_t>(~mask);
      changed = true;
    }
  } else {
    for (int i = 2; i < 8; ++i) {
      if (_keyReport[i] == hidCode) {
        _keyReport[i] = 0;
        changed       = true;
      }
    }
  }
  if (changed) {
    enqueueEp1Report();
  }
}

void SoftUsbTransport::releaseAll() {
  bool changed = false;
  for (int i = 0; i < 8; ++i) {
    if (_keyReport[i] != 0) {
      _keyReport[i] = 0;
      changed       = true;
    }
  }
  if (changed || _ep1QCount > 0) {
    enqueueEp1Report();
  }
}

uint8_t IRAM_ATTR SoftUsbTransport::crc5(uint16_t data11) {
  uint8_t crc = 0x1F;
  for (int i = 0; i < 11; ++i) {
    uint8_t bit = static_cast<uint8_t>((data11 >> i) & 1U);
    if ((crc & 1U) ^ bit) {
      crc = (crc >> 1) ^ 0x14;
    } else {
      crc >>= 1;
    }
  }
  return crc ^ 0x1F;
}

uint16_t IRAM_ATTR SoftUsbTransport::crc16(const uint8_t* data, int len) {
  uint16_t crc = 0xFFFF;
  for (int i = 0; i < len; ++i) {
    uint8_t b = data[i];
    crc = (crc >> 4) ^ kCrc16Nibble[(crc ^ b) & 0x0F];
    crc = (crc >> 4) ^ kCrc16Nibble[(crc ^ (b >> 4)) & 0x0F];
  }
  return crc ^ 0xFFFF;
}

void IRAM_ATTR SoftUsbTransport::pollBusWindow(uint32_t windowCycles) {
  const uint32_t dpMask        = _dpMask;
  const uint32_t busMask       = _busMask;
  uint32_t       tHardStart    = readCycles();
  uint32_t       maxHoldCycles = _configured ? (45UL * 160000UL) : (450UL * 160000UL);
  constexpr uint32_t SLICE_MAX            = 12UL * 160000UL;   // 12ms max per IRQ-off slice
  constexpr uint32_t POST_TX_GRACE_CYCLES = 4UL * 160000UL;    // 4ms window for host SET_REPORT (LEDs)
  constexpr uint32_t EP0_SETTLE_CYCLES    = 300UL * 160UL;     // 300us settle after EP0 completes

  uint32_t tIdleStart = tHardStart;
  uint32_t se0Start   = 0;
  bool     inSe0      = false;

  bool     ep1Handled = false;
  bool     inGrace    = false;
  uint32_t graceUntil = 0;

  while (!ep1Handled &&
         (readCycles() - tIdleStart) < windowCycles &&
         (readCycles() - tHardStart) < maxHoldCycles) {
    uint32_t sliceStart = readCycles();
    portDISABLE_INTERRUPTS();

    while (!ep1Handled &&
           (readCycles() - sliceStart) < SLICE_MAX &&
           (readCycles() - tIdleStart) < windowCycles &&
           (readCycles() - tHardStart) < maxHoldCycles) {
      uint32_t pins = GPIO.in.val & busMask;
      if (pins & dpMask) {
        inSe0 = false;
        uint8_t pktFlags = handleUsbPacket();
        if (!_configured) {
          if (pktFlags != PKT_NONE) {
            tIdleStart = readCycles();
          }
        } else {
          if (pktFlags & PKT_EP0) {
            // Keep polling across active EP0 control transfers (e.g., SET_REPORT for NumLock LED)
            tIdleStart = readCycles();
            if (inGrace && _ep0State == Ep0State::IDLE) {
              graceUntil = readCycles() + EP0_SETTLE_CYCLES;
            }
          }
          if (pktFlags & (PKT_EP1_TX | PKT_EP1_NAK)) {
            if (_ep0State != Ep0State::IDLE) {
              // Never bail out mid-EP0 control transfer!
              tIdleStart = readCycles();
            } else if ((pktFlags & PKT_EP1_TX) || _postConfigGrace > 0) {
              // After sending a key report (e.g. NumLock) or right after SET_CONFIGURATION,
              // hold the bus for up to 5ms so host's immediate SET_REPORT is never missed.
              if (_postConfigGrace > 0) {
                _postConfigGrace = static_cast<uint8_t>(_postConfigGrace - 1U);
              }
              if (!inGrace) {
                inGrace    = true;
                tIdleStart = readCycles();
                graceUntil = tIdleStart + POST_TX_GRACE_CYCLES;
              }
            } else if (!inGrace) {
              // Idle NAK with no pending EP0 transfer -> exit immediately into 15ms I2C window
              ep1Handled = true;
              break;
            }
          }
        }
      } else if (pins == 0) {
        uint32_t now = readCycles();
        if (!inSe0) {
          inSe0    = true;
          se0Start = now;
        } else if ((now - se0Start) >= 320000UL) {  // >= 2.0 ms sustained SE0 = USB Bus Reset
          _address         = 0;
          _pendingAddress  = 0;
          _configured      = false;
          _ep0State        = Ep0State::IDLE;
          _ep0Toggle       = true;
          _ep0NeedZlp      = false;
          _ep0Len          = 0;
          _ep0Offset       = 0;
          _ep1Toggle       = false;
          _postConfigGrace = 0;
          _leds            = 0;
          clearEp1Queue();
          _resetCount++;
          gUsbDiag.resets++;
          // Temporarily re-enable interrupts while waiting for 10-50ms SE0 reset pulse to end
          portENABLE_INTERRUPTS();
          uint32_t waitStart = readCycles();
          while ((GPIO.in.val & busMask) == 0) {
            if ((readCycles() - waitStart) > 9600000UL) break;
          }
          portDISABLE_INTERRUPTS();
          inSe0         = false;
          inGrace       = false;
          tHardStart    = readCycles();
          tIdleStart    = tHardStart;
          sliceStart    = tHardStart;
          maxHoldCycles = 450UL * 160000UL;
          windowCycles  = 35UL * 160000UL;
        }
      } else {
        inSe0 = false;
      }

      if (inGrace && _ep0State == Ep0State::IDLE &&
          static_cast<int32_t>(readCycles() - graceUntil) >= 0) {
        ep1Handled = true;
        break;
      }
    }

    portENABLE_INTERRUPTS();
    // Brief breath lets SysTick & Hardware Interrupt Watchdog (IWDT) service cleanly!
  }

  gUsbDiag.addr       = _address;
  gUsbDiag.configured = _configured ? 1 : 0;
}

// ============================================================================
// Cycle-accurate DPLL NRZI Packet Receiver (IRAM)
// Uses D+ edges for resync and settled bit-center sampling for SE0 detection,
// immune to Low-Speed USB 75-300ns rise/fall crossover transients.
// ============================================================================
int IRAM_ATTR SoftUsbTransport::receivePacket(uint8_t* out, int maxLen,
                                              bool alreadyInSync, uint32_t timeoutCycles) {
  const uint32_t dpMask  = _dpMask;
  const uint32_t busMask = _busMask;
  const uint32_t tStart  = readCycles();

  // Step 1: Wait for SYNC start (K: D+=1)
  if (!alreadyInSync) {
    while ((GPIO.in.val & dpMask) == 0) {
      if ((readCycles() - tStart) > timeoutCycles) return 0;
    }
  }

  // Step 2: Lock onto end of SYNC (KJKJKJKK) using D+ only
  uint32_t tRise = readCycles();
  bool     inK   = ((GPIO.in.val & dpMask) != 0);
  while (true) {
    uint32_t now = readCycles();
    if ((now - tStart) > (timeoutCycles + 1600)) return 0;

    if (GPIO.in.val & dpMask) {
      if (!inK) {
        inK   = true;
        tRise = now;
      } else if ((now - tRise) >= 150) {
        // Confirmed KK at end of SYNC: bit 6 started at tRise, bit 7 ends at tRise + 213.
        // First PID bit starts at tRise + 213, center at tRise + 267.
        break;
      }
    } else {
      inK = false;
    }
  }

  // Step 3: Edge-resynchronized NRZI decode + bit-unstuffing
  uint32_t prevDp      = dpMask;              // SYNC ends in K (D+=1)
  uint32_t bitCenter   = tRise + 267;         // Center of first PID bit
  uint32_t guardUntil  = tRise + 195;         // Ignore transitions before PID bit 0 starts
  uint8_t  frac        = 0;
  int      ones        = 0;
  int      bitPos      = 0;
  int      byteCount   = 0;
  uint8_t  curByte     = 0;

  while (byteCount < maxLen) {
    // Wait out ringing guard window
    while (static_cast<int32_t>(readCycles() - guardUntil) < 0) {}

    bool     edgeSeen = false;
    uint32_t tEdge    = 0;
    uint32_t curDp    = prevDp;

    // Watch for D+ transition up to bitCenter
    while (true) {
      uint32_t now = readCycles();
      curDp = GPIO.in.val & dpMask;
      if (curDp != prevDp) {
        edgeSeen = true;
        tEdge    = now;
        break;
      }
      if (static_cast<int32_t>(now - bitCenter) >= 0) {
        break;
      }
    }

    if (edgeSeen) {
      if (curDp == 0) {
        // Wait until settled bit center (+53 cycles = 330ns) to distinguish J from EOP SE0
        uint32_t settleAt = tEdge + HALF_BIT_CYCLES;
        while (static_cast<int32_t>(readCycles() - settleAt) < 0) {}
        if ((GPIO.in.val & busMask) == 0) {
          // Settled SE0 -> genuine End of Packet!
          break;
        }
      }

      prevDp     = curDp;
      guardUntil = tEdge + 68;
      bitCenter  = tEdge + HALF_BIT_CYCLES + BIT_CYCLES_NOM;
      frac       = 0;

      if (ones == 6) {
        // Stuffed '0' bit — discard and continue
        ones = 0;
        continue;
      }
      ones = 0;
      // Decoded bit is 0 (curByte bit already 0)
    } else {
      // No D+ edge before bitCenter -> check if bus is in SE0 (after J state)
      if ((GPIO.in.val & busMask) == 0) {
        break;
      }
      ones++;
      guardUntil = bitCenter + 16;
      bitCenter += BIT_CYCLES_NOM;
      if (++frac == 3) {
        frac = 0;
        bitCenter--;  // Exact 106.667 cycles/bit
      }
      curByte |= static_cast<uint8_t>(1U << bitPos);
    }

    if (++bitPos == 8) {
      out[byteCount++] = curByte;
      curByte          = 0;
      bitPos           = 0;
    }
  }

  // Wait briefly for EOP SE0 -> J recovery (max ~4us)
  uint32_t eopWait = readCycles();
  while ((GPIO.in.val & busMask) == 0) {
    if ((readCycles() - eopWait) > 700) break;
  }

  return byteCount;
}

// ============================================================================
// Pre-encoded Zero-Jitter NRZI Packet Transmitter (100% IRAM, zero libc calls)
// ============================================================================
void IRAM_ATTR SoftUsbTransport::encodePacketSymbols(const uint8_t* raw, int len,
                                                     uint8_t* symsOut, int* symLenOut) {
  int n = 0;

  // SYNC: K J K J K J K K
  symsOut[n++] = SYM_K;
  symsOut[n++] = SYM_J;
  symsOut[n++] = SYM_K;
  symsOut[n++] = SYM_J;
  symsOut[n++] = SYM_K;
  symsOut[n++] = SYM_J;
  symsOut[n++] = SYM_K;
  symsOut[n++] = SYM_K;

  uint8_t cur  = SYM_K;
  int     ones = 0;

  for (int i = 0; i < len; ++i) {
    uint8_t b = raw[i];
    for (int bit = 0; bit < 8; ++bit) {
      if (b & (1U << bit)) {
        ones++;
        symsOut[n++] = cur;
        if (ones == 6) {
          cur          = (cur == SYM_K) ? SYM_J : SYM_K;
          symsOut[n++] = cur;
          ones         = 0;
        }
      } else {
        cur          = (cur == SYM_K) ? SYM_J : SYM_K;
        symsOut[n++] = cur;
        ones         = 0;
      }
    }
  }

  // EOP: 2 bit times SE0 + 1 bit time J
  symsOut[n++] = SYM_SE0;
  symsOut[n++] = SYM_SE0;
  symsOut[n++] = SYM_J;
  *symLenOut   = n;
}

void IRAM_ATTR SoftUsbTransport::sendPreEncoded(const uint8_t* syms, int symLen,
                                                uint32_t preDelayCycles) {
  // Optional Hi-Z turnaround wait so upstream hub fully tri-states after EOP J
  if (preDelayCycles > 0) {
    uint32_t tWait = readCycles();
    while ((readCycles() - tWait) < preDelayCycles) {}
  }

  // Atomic 32-bit GPIO register values (zero skew between D+ and D-)
  const uint32_t outBase = GPIO.out.val & ~_busMask;
  const uint32_t lut[3]  = {
      outBase | _dmMask,  // SYM_J   (D+=0, D-=1)
      outBase | _dpMask,  // SYM_K   (D+=1, D-=0)
      outBase             // SYM_SE0 (D+=0, D-=0)
  };

  // Pre-load idle J before enabling output drivers
  GPIO.out.val         = lut[SYM_J];
  GPIO.enable_w1ts.val = _busMask;

  uint32_t nextTick = readCycles() + BIT_CYCLES_NOM;
  uint8_t  frac     = 0;

  for (int i = 0; i < symLen; ++i) {
    while (static_cast<int32_t>(readCycles() - nextTick) < 0) {}
    GPIO.out.val = lut[syms[i]];
    nextTick += BIT_CYCLES_NOM;
    if (++frac == 3) {
      frac = 0;
      nextTick--;
    }
  }

  // Hold final J bit full duration, then release bus back to Hi-Z input
  while (static_cast<int32_t>(readCycles() - nextTick) < 0) {}
  GPIO.enable_w1tc.val = _busMask;
}

void IRAM_ATTR SoftUsbTransport::sendPacket(const uint8_t* raw, int len,
                                              uint32_t preDelayCycles) {
  uint8_t syms[136];
  int     n = 0;
  encodePacketSymbols(raw, len, syms, &n);
  sendPreEncoded(syms, n, preDelayCycles);
}

void IRAM_ATTR SoftUsbTransport::sendHandshake(uint8_t pid) {
  sendPacket(&pid, 1);
}

void IRAM_ATTR SoftUsbTransport::sendDataPacket(uint8_t pid, const uint8_t* payload, int len) {
  uint8_t pkt[12];
  pkt[0] = pid;
  if (len > 0 && payload != nullptr) {
    for (int i = 0; i < len; ++i) pkt[1 + i] = payload[i];
  }
  uint16_t crc = crc16(payload, len);
  pkt[1 + len] = static_cast<uint8_t>(crc & 0xFF);
  pkt[2 + len] = static_cast<uint8_t>((crc >> 8) & 0xFF);
  sendPacket(pkt, len + 3);
}

void IRAM_ATTR SoftUsbTransport::queueEp0Response(const uint8_t* data, uint16_t len, uint16_t reqLen) {
  uint16_t sendLen = (reqLen < len) ? reqLen : len;
  if (sendLen > sizeof(_ep0Buf)) sendLen = sizeof(_ep0Buf);
  if (sendLen > 0 && data != nullptr) {
    for (uint16_t i = 0; i < sendLen; ++i) _ep0Buf[i] = data[i];
  }
  _ep0Len     = sendLen;
  _ep0Offset  = 0;
  _ep0Toggle  = true;  // Data stage always begins with DATA1
  // USB 1.1: if response is shorter than wLength and an exact multiple of 8, send trailing ZLP
  _ep0NeedZlp = (sendLen < reqLen) && (sendLen > 0) && ((sendLen & 7U) == 0);
  _ep0State   = Ep0State::DATA_IN;
}

void IRAM_ATTR SoftUsbTransport::processSetup(const uint8_t* s) {
  const uint8_t  bmRequestType = s[0];
  const uint8_t  bRequest      = s[1];
  const uint16_t wValue        = static_cast<uint16_t>(s[2] | (s[3] << 8));
  const uint16_t wLength       = static_cast<uint16_t>(s[6] | (s[7] << 8));

  _setupCount = _setupCount + 1;
  _ep0Len     = 0;
  _ep0Offset  = 0;
  _ep0Toggle  = true;
  _ep0NeedZlp = false;
  _ep0State   = Ep0State::IDLE;

  // Standard Device / Interface IN requests
  if (bmRequestType == 0x80 || bmRequestType == 0x81) {
    if (bRequest == 0x06) {  // GET_DESCRIPTOR
      const uint8_t descType  = static_cast<uint8_t>(wValue >> 8);
      const uint8_t descIndex = static_cast<uint8_t>(wValue & 0xFF);
      const uint8_t* ptr      = nullptr;
      uint16_t       len      = 0;

      switch (descType) {
        case DESC_DEVICE:
          ptr = kDeviceDesc;
          len = sizeof(kDeviceDesc);
          break;
        case DESC_CONFIGURATION:
          ptr = kConfigDesc;
          len = sizeof(kConfigDesc);
          break;
        case DESC_HID:
          ptr = &kConfigDesc[18];
          len = 9;
          break;
        case DESC_HID_REPORT:
          ptr = kHidReportDesc;
          len = sizeof(kHidReportDesc);
          break;
        case DESC_STRING:
          switch (descIndex) {
            case 0: ptr = kStrLang; len = sizeof(kStrLang); break;
            case 1: ptr = kStrMfg;  len = sizeof(kStrMfg);  break;
            case 2: ptr = kStrProd; len = sizeof(kStrProd); break;
            case 3: ptr = kStrSer;  len = sizeof(kStrSer);  break;
            default: break;
          }
          break;
        default:
          break;
      }

      if (ptr != nullptr) {
        queueEp0Response(ptr, len, wLength);
      }
      return;
    }

    if (bRequest == 0x00) {  // GET_STATUS
      static const uint8_t kZero2[2] = {0, 0};
      queueEp0Response(kZero2, 2, wLength);
      return;
    }

    if (bRequest == 0x08) {  // GET_CONFIGURATION
      uint8_t cfg = _configured ? 1 : 0;
      queueEp0Response(&cfg, 1, wLength);
      return;
    }
    return;
  }

  // Standard Device OUT requests
  if (bmRequestType == 0x00) {
    if (bRequest == 0x05) {  // SET_ADDRESS
      _pendingAddress = static_cast<uint8_t>(wValue & 0x7F);
      _ep0State       = Ep0State::STATUS_IN;
      return;
    }
    if (bRequest == 0x09) {  // SET_CONFIGURATION
      _configured      = (wValue != 0);
      _ep1Toggle       = false;
      _postConfigGrace = _configured ? 12 : 0;
      _ep0State        = Ep0State::STATUS_IN;
      return;
    }
    // CLEAR_FEATURE / SET_FEATURE -> accept with ZLP status
    _ep0State = Ep0State::STATUS_IN;
    return;
  }

  // Standard Endpoint OUT requests (e.g., CLEAR_FEATURE ENDPOINT_HALT on EP1)
  if (bmRequestType == 0x02) {
    if (bRequest == 0x01) {  // CLEAR_FEATURE
      const uint16_t wIndex = static_cast<uint16_t>(s[4] | (s[5] << 8));
      if ((wIndex & 0x8F) == 0x81) {
        _ep1Toggle = false;
      }
    }
    _ep0State = Ep0State::STATUS_IN;
    return;
  }

  // HID Class OUT requests (bmRequestType == 0x21)
  if (bmRequestType == 0x21) {
    if (bRequest == 0x09 && wLength >= 1) {  // SET_REPORT
      // Output Report (type 2) carries the 1-byte Keyboard LED state (bit 0 = NumLock)
      _ep0State = ((wValue >> 8) == 0x02) ? Ep0State::DATA_OUT_LED : Ep0State::DATA_OUT_IGNORE;
      return;
    }
    if (bRequest == 0x0A) {  // SET_IDLE
      _idleRate = static_cast<uint8_t>(wValue >> 8);
      _ep0State = Ep0State::STATUS_IN;
      return;
    }
    if (bRequest == 0x0B) {  // SET_PROTOCOL
      _protocol = static_cast<uint8_t>(wValue & 0xFF);
      _ep0State = Ep0State::STATUS_IN;
      return;
    }
    _ep0State = Ep0State::STATUS_IN;
    return;
  }

  // HID Class IN requests (bmRequestType == 0xA1)
  if (bmRequestType == 0xA1) {
    if (bRequest == 0x01) {  // GET_REPORT
      queueEp0Response(_keyReport, 8, wLength);
      return;
    }
    if (bRequest == 0x02) {  // GET_IDLE
      uint8_t r = _idleRate;
      queueEp0Response(&r, 1, wLength);
      return;
    }
    if (bRequest == 0x03) {  // GET_PROTOCOL
      uint8_t p = _protocol;
      queueEp0Response(&p, 1, wLength);
      return;
    }
  }
}

uint8_t IRAM_ATTR SoftUsbTransport::handleUsbPacket() {
  uint8_t pktFlags = PKT_NONE;
  uint8_t rx[16];
  int len = receivePacket(rx, sizeof(rx), /*alreadyInSync=*/true, 800);
  if (len > 0) {
    gUsbDiag.rawPkts++;
    logUsbTrace(rx, len);
  }
  if (len >= 3) {
    const uint8_t pid = rx[0];
    // Validate PID check nibble
    if (((pid ^ (pid >> 4)) & 0x0F) == 0x0F) {
      const uint16_t token16 = static_cast<uint16_t>(rx[1] | (rx[2] << 8));
      const uint8_t  rxCrc5  = static_cast<uint8_t>((token16 >> 11) & 0x1F);
      if (rxCrc5 != crc5(token16 & 0x07FF)) {
        gUsbDiag.crc5Bad++;
        return PKT_NONE;
      }
      const uint8_t addr = rx[1] & 0x7F;
      const uint8_t endp = static_cast<uint8_t>(((rx[1] >> 7) & 0x01) | ((rx[2] & 0x07) << 1));

      if (addr == _address) {
        _rxPackets = _rxPackets + 1;
        gUsbDiag.validPkts++;

        switch (pid) {
          case PID_SETUP: {
            // Immediately capture following DATA0 packet (arrives ~2-6us after SETUP)
            uint8_t data[16];
            int dlen = receivePacket(data, sizeof(data), /*alreadyInSync=*/false, 3500);
            if (dlen > 0) logUsbTrace(data, dlen);
            if (dlen >= 11 && data[0] == PID_DATA0) {
              uint16_t rxCrc   = static_cast<uint16_t>(data[9] | (data[10] << 8));
              uint16_t calcCrc = crc16(&data[1], 8);
              if (rxCrc == calcCrc) {
                sendHandshake(PID_ACK);
                gUsbDiag.setups++;
                processSetup(&data[1]);
                pktFlags |= PKT_EP0;
              }
            }
            break;
          }

          case PID_IN: {
            if (endp == 0) {
              pktFlags |= PKT_EP0;
              if (_ep0State == Ep0State::DATA_IN) {
                if (_ep0Offset < _ep0Len) {
                  uint16_t rem   = _ep0Len - _ep0Offset;
                  uint8_t  chunk = (rem > 8) ? 8 : static_cast<uint8_t>(rem);
                  sendDataPacket(_ep0Toggle ? PID_DATA1 : PID_DATA0, &_ep0Buf[_ep0Offset], chunk);

                  uint8_t hs[4];
                  int hlen = receivePacket(hs, sizeof(hs), false, 3000);
                  if (hlen >= 1 && hs[0] == PID_ACK) {
                    _ep0Offset += chunk;
                    _ep0Toggle = !_ep0Toggle;
                    if (_ep0Offset >= _ep0Len && !_ep0NeedZlp) {
                      _ep0State = Ep0State::STATUS_OUT;
                    }
                  }
                } else if (_ep0NeedZlp) {
                  sendDataPacket(_ep0Toggle ? PID_DATA1 : PID_DATA0, nullptr, 0);
                  uint8_t hs[4];
                  int hlen = receivePacket(hs, sizeof(hs), false, 3000);
                  if (hlen >= 1 && hs[0] == PID_ACK) {
                    _ep0NeedZlp = false;
                    _ep0Toggle  = !_ep0Toggle;
                    _ep0State   = Ep0State::STATUS_OUT;
                  }
                } else {
                  sendHandshake(PID_NAK);
                }
              } else if (_ep0State == Ep0State::STATUS_IN) {
                // Status stage for SET_ADDRESS / SET_CONFIGURATION / SET_IDLE / SET_REPORT
                sendDataPacket(PID_DATA1, nullptr, 0);
                uint8_t hs[4];
                int hlen = receivePacket(hs, sizeof(hs), false, 3000);
                if (hlen >= 1 && hs[0] == PID_ACK) {
                  if (_pendingAddress != 0) {
                    _address        = _pendingAddress;
                    _pendingAddress = 0;
                  }
                  _ep0State = Ep0State::IDLE;
                }
              } else {
                sendHandshake(PID_NAK);
              }
            } else if (endp == 1) {
              if (_configured && _reportDirty) {
                gUsbDiag.ep1Tx++;
                const uint8_t idx = _ep1Toggle ? 1 : 0;
                // Wait 2 bit-times Hi-Z so hub finishes EOP J before we drive SYNC
                sendPreEncoded(_ep1Syms[idx], _ep1SymLen[idx], 2 * BIT_CYCLES_NOM);
                uint8_t hs[4];
                int hlen = receivePacket(hs, sizeof(hs), false, 3500);
                gUsbDiag.ep1LastHs = (hlen >= 1) ? hs[0] : 0x00;
                if (hlen >= 1 && hs[0] == PID_ACK) {
                  gUsbDiag.ep1Ack++;
                  _ep1Toggle = !_ep1Toggle;
                  if (_ep1QCount > 1) {
                    _ep1QHead  = static_cast<uint8_t>((_ep1QHead + 1U) % EP1_QUEUE_SIZE);
                    _ep1QCount = static_cast<uint8_t>(_ep1QCount - 1U);
                    rebuildEp1Packets(_ep1Queue[_ep1QHead]);
                    _reportDirty = true;
                  } else {
                    _ep1QHead    = 0;
                    _ep1QTail    = 0;
                    _ep1QCount   = 0;
                    _reportDirty = false;
                  }
                  pktFlags |= PKT_EP1_TX;
                } else {
                  gUsbDiag.ep1NoAck++;
                  // Stay inside pollBusWindow() to catch immediate host retry!
                }
              } else {
                gUsbDiag.ep1Nak++;
                sendHandshake(PID_NAK);
                pktFlags |= PKT_EP1_NAK;
              }
            } else {
              sendHandshake(PID_STALL);
            }
            break;
          }

          case PID_OUT: {
            if (endp != 0) {
              sendHandshake(PID_STALL);
              break;
            }
            uint8_t data[16];
            int dlen = receivePacket(data, sizeof(data), /*alreadyInSync=*/false, 3500);
            if (dlen >= 3 && (data[0] == PID_DATA0 || data[0] == PID_DATA1)) {
              const int      payloadLen = dlen - 3;
              const uint16_t rxCrc      = static_cast<uint16_t>(data[dlen - 2] | (data[dlen - 1] << 8));
              const uint16_t calcCrc    = (payloadLen > 0) ? crc16(&data[1], payloadLen) : 0x0000;
              if (rxCrc == calcCrc) {
                sendHandshake(PID_ACK);
                gUsbDiag.ep0Out++;
                pktFlags |= PKT_EP0;
                if (_ep0State == Ep0State::DATA_OUT_LED && payloadLen >= 1) {
                  // 1-byte HID Keyboard LED output report (bit 0 = NumLock)
                  _leds             = data[1];
                  gUsbDiag.lastLed  = data[1];
                  gUsbDiag.ledUpdates++;
                  _ep0State         = Ep0State::STATUS_IN;
                } else if (_ep0State == Ep0State::DATA_OUT_IGNORE) {
                  _ep0State = Ep0State::STATUS_IN;
                } else if (_ep0State == Ep0State::STATUS_OUT) {
                  _ep0State = Ep0State::IDLE;
                }
              }
            }
            break;
          }

          default:
            break;
        }
      }
    }
  }
  return pktFlags;
}
