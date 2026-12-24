//
//  QuntisControl - RF controller for Quntis ScreenLinear Monitor LED lamp
//
//  Original Author: ing. A. Vermaning
//  (c) 2023 LEXYINDUSTRIES
//
//  Adapted for ESPHome external component
//
#include "quntis_control.h"

#include "esphome/core/log.h"

static const char* const TAG = "quntis";

QuntisControl::QuntisControl() {}

void QuntisControl::set_pins(uint8_t ce_pin, uint8_t csn_pin) {
    _ce_pin = ce_pin;
    _csn_pin = csn_pin;
}

void QuntisControl::set_device_address(const std::vector<uint8_t>& addr) {
    for (size_t i = 0; i < ADDRESS_LENGTH && i < addr.size(); i++) {
        _address[i] = addr[i];
    }
}

void QuntisControl::set_device_payload(const std::vector<uint8_t>& payload) {
    for (size_t i = 0; i < 4 && i < payload.size(); i++) {
        _payload[i] = payload[i];
    }
}

void QuntisControl::add_raw_packet(uint8_t cmd, uint8_t burst, const std::vector<uint8_t>& packet) {
    if (cmd >= RAW_COMMAND_COUNT || packet.empty() || packet.size() > 32) {
        return;
    }
    if (_raw[cmd].size() <= burst) {
        _raw[cmd].resize(burst + 1);
    }
    _raw[cmd][burst].push_back(packet);
    if (packet.size() > _raw_max_len) {
        _raw_max_len = packet.size();
    }
    _raw_mode = true;
}

bool QuntisControl::begin() {
    _index = 0;

    if (_radio) {
        delete _radio;
    }
    _radio = new XN297(_ce_pin, _csn_pin);

    if (!_radio->begin()) {
        ESP_LOGE(TAG, "RF24 initialization failed! Check wiring: CE=%d CSN=%d", _ce_pin, _csn_pin);
        return false;
    }

    _radio->setPALevel(RF24_PA_MAX);
    _radio->setChannel(2);
    // PRO+: 5 address + 6 payload + 2 CRC bytes. Raw mode: longest captured packet.
    _radio->setPayloadSize(_raw_mode ? _raw_max_len : 11 + 2);
    _radio->disableAckPayload();
    _radio->disableDynamicPayloads();
    _radio->setDataRate(RF24_1MBPS);
    _radio->openWritingPipe(_address);
    _radio->setAutoAck(false);
    _radio->setAddressWidth(5);
    _radio->disableCRC();
    _radio->setRetries(0, 0);

    // Sets the nRF24 TX address to the XN297 preamble. Raw packets already start
    // with the scrambled device address, so the same setup works for both modes.
    _radio->XN297_SetTXAddr(_address, ADDRESS_LENGTH);

    ESP_LOGI(TAG, "RF24 initialized: CE=%d CSN=%d", _ce_pin, _csn_pin);
    if (_raw_mode) {
        ESP_LOGI(TAG, "Raw replay mode: packet length %d, bursts on/off=%d brighter=%d dimmer=%d cooler=%d warmer=%d",
                 _raw_max_len, (int)_raw[RAW_ON_OFF].size(), (int)_raw[RAW_BRIGHTER].size(),
                 (int)_raw[RAW_DIMMER].size(), (int)_raw[RAW_COOLER].size(), (int)_raw[RAW_WARMER].size());
    } else {
        ESP_LOGI(TAG, "Device address: %02X %02X %02X %02X %02X",
                 _address[0], _address[1], _address[2], _address[3], _address[4]);
        ESP_LOGI(TAG, "Device payload prefix: %02X %02X %02X %02X",
                 _payload[0], _payload[1], _payload[2], _payload[3]);
    }

    return true;
}

void QuntisControl::OnOff() {
    if (_raw_mode) {
        SendRaw(RAW_ON_OFF);
        return;
    }
    SendCommand(QUNTIS_CMD_ONOFF, true);
}

void QuntisControl::Dim(bool up, bool repeat) {
    if (_raw_mode) {
        SendRaw(up ? RAW_BRIGHTER : RAW_DIMMER);
        return;
    }
    SendCommand(QUNTIS_CMD_DIM | (uint8_t)(up ? QUNTIS_CMD_UP : QUNTIS_CMD_DOWN), repeat);
}

// up = colder (towards min_mireds), down = warmer
void QuntisControl::Color(bool up, bool repeat) {
    if (_raw_mode) {
        SendRaw(up ? RAW_COOLER : RAW_WARMER);
        return;
    }
    SendCommand(QUNTIS_CMD_COLOR | (uint8_t)(up ? QUNTIS_CMD_UP : QUNTIS_CMD_DOWN), repeat);
}

void QuntisControl::SendRaw(QuntisRawCommand cmd) {
    std::vector<RawBurst>& bursts = _raw[cmd];
    if (bursts.empty()) {
        ESP_LOGW(TAG, "No raw burst configured for command %d", (int)cmd);
        return;
    }
    const RawBurst& burst = bursts[_raw_next[cmd]];
    ESP_LOGD(TAG, "SendRaw cmd=%d burst=%d/%d packets=%d", (int)cmd, (int)_raw_next[cmd] + 1,
             (int)bursts.size(), (int)burst.size());
    _raw_next[cmd] = (_raw_next[cmd] + 1) % bursts.size();

    // Send each packet several times back-to-back, as the remote does. Never restart
    // the burst from its first packet: the counter would go backwards and the lamp
    // treats that as a second press (on/off would toggle twice).
    for (const std::vector<uint8_t>& packet : burst) {
        for (int i = 0; i < RAW_PACKET_REPEAT; i++) {
            _radio->write(packet.data(), packet.size());
            delayMicroseconds(RAW_PACKET_DELAY_US);
        }
        yield();  // Let WiFi/system tasks run
    }
}

void QuntisControl::SendCommand(uint8_t cmd, bool repeat) {
    _payload[PL_CMD] = cmd;
    _payload[PL_INDEX] = _index++;

    ESP_LOGD(TAG, "SendCommand cmd=0x%02X idx=%d repeat=%s", cmd, _payload[PL_INDEX], repeat ? "true" : "false");

    if (repeat) {
        for (int i = 0; i < TX_REPEAT; i++) {
            bool ok = _radio->XN297_WritePayload(_payload, PAYLOAD_LENGTH);
            if (i == 0) {
                ESP_LOGD(TAG, "XN297_WritePayload: %s", ok ? "OK" : "FAIL");
            }
            if (i < TX_REPEAT - 1) {
                delayMicroseconds(TX_REPEAT_DELAY * 1000);
                yield();  // Let WiFi/system tasks run
            }
        }
    } else {
        bool ok = _radio->XN297_WritePayload(_payload, PAYLOAD_LENGTH);
        ESP_LOGD(TAG, "XN297_WritePayload: %s", ok ? "OK" : "FAIL");
    }
}

long QuntisControl::GetPacketCount() {
    return _radio ? _radio->GetPacketCount() : 0;
}
