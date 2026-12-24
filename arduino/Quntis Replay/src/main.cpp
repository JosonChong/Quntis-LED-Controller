// Quntis replay controller (proof of concept)
//
// This remote's protocol differs from the PRO+ handled by the ESPHome component,
// but the lamp accepts recorded packets replayed byte-for-byte, so we simply
// retransmit a captured burst per button (see bursts.h).
//
// Wiring (ESP32-C3 SuperMini): CE=1, CSN=5, SCK=2, MISO=3, MOSI=4
// Serial (115200): o=on/off, u=brighter, d=dimmer, w=warmer, c=cooler
#include <Arduino.h>
#include <SPI.h>
#include <RF24.h>
#include "bursts.h"

#define CE_PIN 1
#define CSN_PIN 5

RF24 radio(CE_PIN, CSN_PIN);

void sendBurst(const Burst& b) {
    Serial.printf("[TX] %s (%u packets)\n", b.name, (unsigned)b.n);
    // Send each packet 3 times back-to-back like the remote does. Never replay the
    // whole burst again from the start: the counter would go backwards and the
    // lamp treats that as a second press (on/off then toggles twice).
    for (uint8_t i = 0; i < b.n; i++)
        for (int rep = 0; rep < 3; rep++) {
            radio.write(b.pk[i], 16);
            delayMicroseconds(1500);
        }
}

void setup() {
    Serial.begin(115200);
    delay(3000);
    SPI.begin(2, 3, 4, CSN_PIN);
    if (!radio.begin(&SPI, CE_PIN, CSN_PIN)) {
        Serial.println("[ERROR] NRF24L01 not found");
        while (1) delay(1000);
    }
    radio.setChannel(2);
    radio.setDataRate(RF24_1MBPS);
    radio.setAutoAck(false);
    radio.disableCRC();
    radio.setRetries(0, 0);
    radio.disableDynamicPayloads();
    radio.setPayloadSize(16);
    radio.setAddressWidth(5);
    radio.setPALevel(RF24_PA_HIGH);
    // XN297 preamble as the nRF24 TX address (same as components/quntis_light/xn297.cpp)
    const uint8_t preamble[5] = {0x55, 0x0F, 0x71, 0x0C, 0x00};
    radio.openWritingPipe(preamble);
    radio.stopListening();
    Serial.println("[OK] ready: o=on/off u=brighter d=dimmer w=warmer c=cooler");
}

void loop() {
    if (!Serial.available()) return;
    char c = Serial.read();
    for (const Burst& b : BURSTS)
        if (b.key == c) sendBurst(b);
}
