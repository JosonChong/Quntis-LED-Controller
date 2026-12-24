#pragma once

//
//  QuntisControl - RF controller for Quntis ScreenLinear Monitor LED lamp
//
//  Original Author: ing. A. Vermaning
//  (c) 2023 LEXYINDUSTRIES
//
//  Adapted for ESPHome external component: configurable pins and addresses
//

#include "xn297.h"
#include <string>
#include <vector>

#define TX_REPEAT 6
#define TX_REPEAT_DELAY 5
#define PAYLOAD_LENGTH 6
#define ADDRESS_LENGTH 5

// Payload indices
#define PL_INDEX 4
#define PL_CMD 5

// Quntis Commands
#define QUNTIS_CMD_ONOFF 0x20
#define QUNTIS_CMD_DIM 0x40
#define QUNTIS_CMD_COLOR 0x30
#define QUNTIS_CMD_DOWN 0x8
#define QUNTIS_CMD_UP 0x0

// Raw replay mode: for remotes whose protocol differs from the PRO+, packets
// captured with the sniffer are retransmitted byte-for-byte.
#define RAW_PACKET_REPEAT 3
#define RAW_PACKET_DELAY_US 1500

enum QuntisRawCommand : uint8_t {
  RAW_ON_OFF = 0,
  RAW_BRIGHTER,
  RAW_DIMMER,
  RAW_COOLER,
  RAW_WARMER,
  RAW_COMMAND_COUNT,
};

class QuntisControl {
 public:
  QuntisControl();
  ~QuntisControl() { delete _radio; }

  void set_pins(uint8_t ce_pin, uint8_t csn_pin);
  void set_device_address(const std::vector<uint8_t> &addr);
  void set_device_payload(const std::vector<uint8_t> &payload);
  // Adds one captured packet to burst `burst` of `cmd` (a QuntisRawCommand).
  // Configuring any raw packet switches the controller to raw replay mode.
  void add_raw_packet(uint8_t cmd, uint8_t burst, const std::vector<uint8_t> &packet);
  bool is_raw_mode() const { return _raw_mode; }
  size_t raw_burst_count(uint8_t cmd) const { return cmd < RAW_COMMAND_COUNT ? _raw[cmd].size() : 0; }

  bool begin();

  void OnOff();
  void Dim(bool up, bool repeat = true);
  void Color(bool up, bool repeat = true);

  long GetPacketCount();

  const uint8_t* get_address() const { return _address; }
  const uint8_t* get_payload() const { return _payload; }
  std::string get_rf_info() const;

 private:
  using RawBurst = std::vector<std::vector<uint8_t>>;

  void SendCommand(uint8_t cmd, bool repeat);
  void SendRaw(QuntisRawCommand cmd);

  XN297 *_radio{nullptr};
  uint8_t _ce_pin{1};
  uint8_t _csn_pin{5};

  uint8_t _address[ADDRESS_LENGTH] = {0};
  uint8_t _payload[PAYLOAD_LENGTH] = {0};

  uint8_t _index{0};

  // Raw replay mode. Each command can have several captured bursts (one press
  // each); they are used in rotation so consecutive steps carry different counters.
  bool _raw_mode{false};
  uint8_t _raw_max_len{0};
  std::vector<RawBurst> _raw[RAW_COMMAND_COUNT];
  size_t _raw_next[RAW_COMMAND_COUNT] = {0};
};
