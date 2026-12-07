#pragma once

#include <Arduino.h>
#include <esp_attr.h>
#include <stdint.h>
#include "HidTransport.h"

class SoftUsbTransport : public HidTransport {
public:
  SoftUsbTransport(uint8_t pinDp, uint8_t pinDm, uint8_t pinExtPullup);

  bool          begin() override;
  void          task() override;
  bool          isConnected() const override { return _configured; }
  void          pressRaw(uint8_t hidCode) override;
  void          releaseRaw(uint8_t hidCode) override;
  void          releaseAll() override;
  uint8_t       getLedState() const override { return _leds; }
  void          setBatteryLevel(uint8_t pct) override { (void)pct; }
  bool          hasBondedDevices() const override { return false; }
  void          clearBonds() override {}
  TransportMode mode() const override { return TransportMode::USB; }
  const char*   modeName() const override { return "USB"; }

  // Diagnostics for UART0 console
  bool     usingExternalPullup() const { return _usingExtPullup; }
  uint8_t  usbAddress() const { return _address; }
  uint32_t packetCount() const { return _rxPackets; }
  uint32_t setupCount() const { return _setupCount; }
  uint32_t resetCount() const { return _resetCount; }

  // Survives ESP.restart(): dump last SoftUSB packets from RTC RAM
  static void dumpLastRtcDiag(Stream* out);

  // Restore hardware USB Serial/JTAG (Full-Speed /dev/ttyACM0) after SoftUSB mode
  static void restoreHardwareUsbCdc(uint8_t pinDp, uint8_t pinDm, uint8_t pinExtPullup);

private:
  enum class Ep0State : uint8_t {
    IDLE = 0,
    DATA_IN,
    STATUS_IN,
    DATA_OUT_LED,
    DATA_OUT_IGNORE,
    STATUS_OUT,
  };

  bool detectExternalPullup();
  void setPullupEnabled(bool enabled);
  void handleBusReset();

  void pollBusWindow(uint32_t windowCycles);
  uint8_t handleUsbPacket();

  int  receivePacket(uint8_t* out, int maxLen, bool alreadyInSync, uint32_t timeoutCycles);
  void encodePacketSymbols(const uint8_t* raw, int len, uint8_t* symsOut, int* symLenOut);
  void sendPreEncoded(const uint8_t* syms, int symLen, uint32_t preDelayCycles = 0);
  void sendPacket(const uint8_t* raw, int len, uint32_t preDelayCycles = 0);
  void sendHandshake(uint8_t pid);
  void sendDataPacket(uint8_t pid, const uint8_t* payload, int len);
  void rebuildEp1Packets(const uint8_t* report);
  void enqueueEp1Report();
  void clearEp1Queue();
  void processSetup(const uint8_t* setup);
  void queueEp0Response(const uint8_t* data, uint16_t len, uint16_t reqLen);

  static uint8_t  crc5(uint16_t data11);
  static uint16_t crc16(const uint8_t* data, int len);

  uint8_t  _pinDp;
  uint8_t  _pinDm;
  uint8_t  _pinExtPullup;
  uint32_t _dpMask;
  uint32_t _dmMask;
  uint32_t _busMask;

  bool     _usingExtPullup = false;

  // USB device state (accessed from IRAM ISR)
  volatile uint8_t  _address        = 0;
  volatile uint8_t  _pendingAddress = 0;
  volatile bool     _configured     = false;
  volatile Ep0State _ep0State       = Ep0State::IDLE;
  volatile bool     _ep0Toggle      = true;
  volatile bool     _ep0NeedZlp     = false;
  volatile bool     _ep1Toggle       = false;
  volatile uint8_t  _postConfigGrace = 0;
  volatile uint8_t  _idleRate        = 0;
  volatile uint8_t  _protocol        = 1;  // 1 = Report protocol
  volatile uint8_t  _leds            = 0;

  // Control endpoint TX buffer (DRAM)
  uint8_t           _ep0Buf[80]     = {0};
  volatile uint16_t _ep0Len         = 0;
  volatile uint16_t _ep0Offset      = 0;

  // HID interrupt endpoint report buffer (8 bytes: mod, res, k0..k5) + 8-deep FIFO
  static constexpr uint8_t EP1_QUEUE_SIZE = 8;
  uint8_t           _keyReport[8]                 = {0};
  uint8_t           _ep1Queue[EP1_QUEUE_SIZE][8]  = {{0}};
  volatile uint8_t  _ep1QHead                     = 0;
  volatile uint8_t  _ep1QTail                     = 0;
  volatile uint8_t  _ep1QCount                    = 0;
  volatile bool     _reportDirty                  = false;
  // Pre-encoded NRZI waveforms for EP1 DATA0 ([0]) & DATA1 ([1]) -> ~0.8us TX turnaround!
  uint8_t           _ep1Syms[2][136]              = {{0}};
  int               _ep1SymLen[2]                 = {0, 0};

  // Telemetry
  volatile uint32_t _rxPackets      = 0;
  volatile uint32_t _setupCount     = 0;
  uint32_t          _resetCount     = 0;
};
