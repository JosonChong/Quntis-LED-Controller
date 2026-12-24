// Quntis USB serial controller
//
// Replays the raw remote packets captured with the sniffer (see bursts.h) on
// command from the PC over USB. No Wi-Fi: tools/quntis_bridge/quntis_bridge.py
// on the PC connects this to Home Assistant through MQTT.
//
// Wiring (ESP32-C3 SuperMini): CE=1, CSN=5, SCK=2, MISO=3, MOSI=4
//
// Protocol (115200 baud, one command per line, answer on its own line):
//   ?        -> "QUNTIS READY 5" (5 = number of levels)
//   o        -> toggle on/off
//   b<1-5>   -> set brightness level (1 dimmest, 5 brightest)
//   k<1-5>   -> set colour temperature level (1 warmest, 5 coolest)
//   r<hex>[,<hex>...] -> send raw 16-byte packets in order (testing)
//   d        -> radio health: "OK d chip=1 cfg=1 pa=2 resets=0 fails=0"
//   p<0-3>   -> transmit power until the next reboot (0 lowest, 3 highest)
// The radio is set up again before every command: after a power dip the nRF24
// silently loses its settings and would send packets nobody can receive.
// Every command answers "OK <line>" when the radio is done, or "ERR <reason>".
#include <Arduino.h>
#include <SPI.h>
#include <RF24.h>
#include "bursts.h"

#define CE_PIN 1
#define CSN_PIN 5
#define PACKET_REPEAT 3
#define PACKET_GAP_US 1500
#define MODE_GAP_MS 100
#define STATUS_LED_PIN 8

RF24 radio(CE_PIN, CSN_PIN);
bool radioOk = false;
int paLevel = RF24_PA_HIGH;
unsigned long lostSettings = 0;  // times the radio had lost its settings
unsigned long failedInits = 0;

// True if the radio still has the settings from setupRadio().
bool radioConfigured() {
    return radio.isChipConnected() && radio.getChannel() == 2 && radio.getPayloadSize() == 16 &&
           radio.getDataRate() == RF24_1MBPS && radio.getPALevel() == paLevel;
}

bool setupRadio() {
    // XN297 preamble as the nRF24 TX address
    static const uint8_t preamble[5] = {0x55, 0x0F, 0x71, 0x0C, 0x00};
    for (int attempt = 0; attempt < 3; attempt++) {
        if (radio.begin(&SPI, CE_PIN, CSN_PIN)) {
            radio.setChannel(2);
            radio.setDataRate(RF24_1MBPS);
            radio.setAutoAck(false);
            radio.disableCRC();
            radio.setRetries(0, 0);
            radio.disableDynamicPayloads();
            radio.setPayloadSize(16);
            radio.setAddressWidth(5);
            radio.setPALevel(paLevel);
            radio.openWritingPipe(preamble);
            radio.stopListening();
            if (radioConfigured()) return true;
        }
        failedInits++;
        delay(20);
    }
    return false;
}

// Each packet goes out 3 times back-to-back like the remote does.
void sendPackets(const uint8_t (*pk)[16], size_t n) {
    for (size_t i = 0; i < n; i++)
        for (int rep = 0; rep < PACKET_REPEAT; rep++) {
            radio.write(pk[i], 16);
            delayMicroseconds(PACKET_GAP_US);
        }
}
#define SEND(a) sendPackets(a, sizeof(a) / 16)

// Select the mode (the lamp remembers it), then tap the bar at the level.
void setLevel(bool color, long level) {
    if (color) SEND(MODE_COLOR);
    else SEND(MODE_BRIGHTNESS);
    delay(MODE_GAP_MS);
    sendPackets(&LEVELS[level - 1], 1);
}

bool sendRaw(String rest) {
    while (rest.length() > 0) {
        int comma = rest.indexOf(',');
        String hex = comma < 0 ? rest : rest.substring(0, comma);
        rest = comma < 0 ? "" : rest.substring(comma + 1);
        hex.replace(" ", "");
        if (hex.length() != 32) return false;
        uint8_t pk[1][16];
        for (int i = 0; i < 16; i++) pk[0][i] = strtoul(hex.substring(i * 2, i * 2 + 2).c_str(), nullptr, 16);
        sendPackets(pk, 1);
    }
    return true;
}

void handleLine(const String& line) {
    if (line.length() == 0) return;
    char key = line[0];
    if (key == '?') {
        Serial.println(radioOk ? "QUNTIS READY " + String(LEVEL_COUNT) : "ERR radio not found");
        return;
    }
    long arg = line.length() > 1 ? line.substring(1).toInt() : -1;
    if (key == 'd') {
        Serial.printf("OK d chip=%d cfg=%d pa=%d resets=%lu fails=%lu\n", radio.isChipConnected(),
                      radioConfigured(), paLevel, lostSettings, failedInits);
        return;
    }
    if (key == 'p') {
        if (arg < 0 || arg > 3) { Serial.println("ERR bad power"); return; }
        paLevel = arg;
    } else if (radioOk && !radioConfigured()) {
        lostSettings++;
    }
    radioOk = setupRadio();
    if (!radioOk) { Serial.println("ERR radio not found"); return; }
    switch (key) {
        case 'p':
            break;
        case 'o':
            SEND(ON_OFF);
            break;
        case 'b':
        case 'k':
            if (arg < 1 || arg > LEVEL_COUNT) { Serial.println("ERR bad level"); return; }
            setLevel(key == 'k', arg);
            break;
        case 'r':
            if (!sendRaw(line.substring(1))) { Serial.println("ERR raw packet must be 16 bytes"); return; }
            break;
        default:
            Serial.println("ERR unknown " + line);
            return;
    }
    Serial.println("OK " + line);
}

void setup() {
    // Blue LED on the C3 SuperMini (GPIO8, active low): left floating it flickers.
    // Keep it off. (The red LED is the power LED, wired to 3.3V; software can't
    // switch it off.)
    pinMode(STATUS_LED_PIN, OUTPUT);
    digitalWrite(STATUS_LED_PIN, HIGH);
    Serial.begin(115200);
    SPI.begin(2, 3, 4, CSN_PIN);
    radioOk = setupRadio();
}

void loop() {
    static String line;
    while (Serial.available()) {
        char c = Serial.read();
        if (c == '\r') continue;
        if (c == '\n') {
            line.trim();
            handleLine(line);
            line = "";
        } else if (line.length() < 400) {
            line += c;
        }
    }
}
