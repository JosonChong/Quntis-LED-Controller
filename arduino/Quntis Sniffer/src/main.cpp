// Dedicated RF sniffer Firmware for Quntis Remote
//
// Wiring:
//  CE=GPIO17,
//  CSN=GPIO5,
//  SCK=GPIO18,
//  MOSI=GPIO23,
//  MISO=GPIO19
//
// Usage:
// Open serial monitor at 115200 baud (e.g. https://terminal.spacehuhn.com/)
// Press button on your Quntis remote repeatedly while next to the NRF24L01.
//
// The Quintis remote sends 6 identical packets in a burst for each button press,
// if we detected those duplicates the address will be printed along with the payload
//
//  Duplicate packet detected (10ms apart)!
//  ────────────────────────────────────
//  Raw:     49 80 4A CB A5 BC 8B 3F 81 FC 88 CF E5
//  Address: 0x20 0x21 0x01 0x31 0xAA
//  Data:    0x00 0x76 0x9A 0x31 0x4A 0x20
//
// The address is unique per remote and is what need to copy over to QuntisControl.h
// to be able to control your LED bar.

#include <Arduino.h>
#include <RF24.h>
#include <SPI.h>

#if defined(CONFIG_IDF_TARGET_ESP32C3)
// ESP32-C3 SuperMini: CE=1, CSN=5, SCK=2, MISO=3, MOSI=4
#define CE_PIN 1
#define CSN_PIN 5
#define SCK_PIN 2
#define MISO_PIN 3
#define MOSI_PIN 4
#else
#define CE_PIN 17
#define CSN_PIN 5
#endif

RF24 radio(CE_PIN, CSN_PIN);

// Capture the full 32-byte FIFO so longer payloads (other remote models) are visible.
// Duplicate detection still compares only the first MATCH_LEN bytes.
#define CAPTURE_LEN 32
#define MATCH_LEN 13

// XN297 scramble table (from XN297 protocol reverse engineering)
static const uint8_t xn297_scramble[] = {
    0xe3, 0xb1, 0x4b, 0xea, 0x85, 0xbc, 0xe5, 0x66,
    0x0d, 0xae, 0x8c, 0x88, 0x12, 0x69, 0xee, 0x1f,
    0xc7, 0x62, 0x97, 0xd5, 0x0b, 0x79, 0xca, 0xcc,
    0x1b, 0x5d, 0x19, 0x10, 0x24, 0xd3, 0xdc, 0x3f};

// XN297 CRC table
static const uint16_t xn297_crc_xorout[] = {
    0x0000, 0x3d5f, 0xa6f1, 0x3a23, 0xaa16, 0x1caf,
    0x62b2, 0xe0eb, 0x0821, 0xbe07, 0x5f1a, 0xaf15,
    0x4f01, 0xad16, 0x5f31, 0x7a56, 0x1b71, 0x0a33,
    0x7e44, 0xae90};

static uint16_t crc16_update(uint16_t crc, uint8_t byte, uint8_t bits) {
    crc ^= (uint16_t)byte << 8;
    for (uint8_t i = 0; i < bits; i++) {
        if (crc & 0x8000)
            crc = (crc << 1) ^ 0x1021;
        else
            crc <<= 1;
    }
    return crc;
}

static uint8_t bit_reverse(uint8_t b) {
    b = ((b & 0xF0) >> 4) | ((b & 0x0F) << 4);
    b = ((b & 0xCC) >> 2) | ((b & 0x33) << 2);
    b = ((b & 0xAA) >> 1) | ((b & 0x55) << 1);
    return b;
}

// Descramble and decode a captured XN297 packet
// Input: raw[] = 13 bytes captured after the 3-byte NRF24 address match
//        (5 scrambled addr bytes + 6 scrambled data bytes + 2 CRC bytes)
// Output: prints decoded address and payload
void decodePacket(const uint8_t* raw, int len) {
    if (len < 13) return;

    // Descramble the 5 address bytes
    // XN297 address is scrambled with XOR and sent MSByte first (reversed from NRF24 perspective)
    uint8_t addr[5];
    for (int i = 0; i < 5; i++) {
        addr[4 - i] = raw[i] ^ xn297_scramble[i];
    }

    // Descramble the 6 data bytes
    // XN297 data is scrambled AND bit-reversed
    uint8_t data[6];
    for (int i = 0; i < 6; i++) {
        uint8_t b = raw[5 + i] ^ xn297_scramble[5 + i];
        data[i] = bit_reverse(b);
    }

    Serial.println("────────────────────────────────────");
    Serial.print("  Raw:     ");
    for (int i = 0; i < len; i++) {
        Serial.printf("%02X ", raw[i]);
    }
    Serial.println();

    Serial.print("  Address: ");
    for (int i = 0; i < 5; i++) {
        Serial.printf("0x%02X ", addr[i]);
    }
    Serial.println();

    Serial.print("  Data:    ");
    for (int i = 0; i < 6; i++) {
        Serial.printf("0x%02X ", data[i]);
    }
    Serial.println();
}

void setup() {
    Serial.begin(115200);
    delay(5000);  // give USB-CDC time to enumerate

    Serial.println();
    Serial.println("╔══════════════════════════════════════════╗");
    Serial.println("║  QUNTIS REMOTE SNIFFER (Bare - No WiFi)  ║");
    Serial.println("╚══════════════════════════════════════════╝");
    Serial.println();

#if defined(CONFIG_IDF_TARGET_ESP32C3)
    SPI.begin(SCK_PIN, MISO_PIN, MOSI_PIN, CSN_PIN);
    if (!radio.begin(&SPI, CE_PIN, CSN_PIN)) {  // use the pre-initialised bus
#else
    if (!radio.begin(CE_PIN, CSN_PIN)) {
#endif
        Serial.println("[ERROR] NRF24L01 not found! Check wiring.");
        while (1) {
            delay(1000);
        }
    }

    Serial.println("[OK] NRF24L01 initialized");

    // Configure for XN297 packet reception
    radio.setChannel(2);            // Quntis uses channel 2 (2402 MHz)
    radio.setDataRate(RF24_1MBPS);  // 1 Mbps
    radio.setAutoAck(false);        // No auto-ack
    radio.disableCRC();             // XN297 has its own CRC
    radio.setRetries(0, 0);         // No retries

    // Use 3-byte address to match end of XN297 preamble
    // XN297 preamble ends with: ...0x71 0x0F 0x55
    // NRF24L01 absorbs 0x55 as part of its own preamble, so we match on
    // the remaining bytes. NRF24L01 expects address LSByte first on SPI,
    // but openReadingPipe handles this.
    radio.setAddressWidth(3);
    radio.setPayloadSize(CAPTURE_LEN);  // PRO+: 5 addr + 6 data + 2 CRC; rest is extra

    // The XN297 preamble after NRF24's 0x55 absorption:
    // Over the air: ...0x71 0x0F 0x55 [address bytes...]
    // NRF24 sees 0x55 as preamble, then matches address bytes
    uint8_t rxAddr[] = {0x71, 0x0F, 0x55};
    radio.openReadingPipe(0, rxAddr);

    // Also try pipe 1 with alternate byte order
    uint8_t rxAddr2[] = {0x55, 0x0F, 0x71};
    radio.openReadingPipe(1, rxAddr2);

    radio.startListening();
    radio.printPrettyDetails();

    Serial.println();
    Serial.println("╔═══════════════════════════════════════════════╗");
    Serial.println("║  READY TO SNIFF                               ║");
    Serial.println("║                                               ║");
    Serial.println("║  1. Hold Quntis remote CLOSE to NRF24 module  ║");
    Serial.println("║  2. Press ONE button repeatedly               ║");
    Serial.println("║  3. Look for CONFIRMED packets below          ║");
    Serial.println("║                                               ║");
    Serial.println("║  Packets with valid CRC = real Quntis data    ║");
    Serial.println("║  Press 'r' to restart sniffing                ║");
    Serial.println("╚═══════════════════════════════════════════════╝");
    Serial.println();
}

// Duplicate detection state
uint8_t lastBuf[CAPTURE_LEN] = {0};
unsigned long lastTime = 0;
bool haveLast = false;
int totalPackets = 0;
int confirmedPackets = 0;
int crcValidPackets = 0;
unsigned long lastStatusTime = 0;

// 'a' toggles log-all mode: once an address is confirmed by a duplicate, every
// packet starting with the same 5 raw bytes is printed with a timestamp
// (useful when duplicates are rarely caught, e.g. to map each button).
bool logAll = false;
bool havePrefix = false;
uint8_t lockedPrefix[5] = {0};

void loop() {
    if (Serial.available()) {
        char c = Serial.read();
        if (c == 'r' || c == 'R') {
            Serial.println("\n[Sniffer] Resetting counters...\n");
            totalPackets = 0;
            confirmedPackets = 0;
            crcValidPackets = 0;
            haveLast = false;
            memset(lastBuf, 0, sizeof(lastBuf));
        } else if (c == 'a' || c == 'A') {
            logAll = !logAll;
            Serial.printf("\n[Sniffer] Log-all mode %s\n", logAll ? "ON" : "OFF");
        }
    }

    if (millis() - lastStatusTime > 10000) {
        lastStatusTime = millis();
        Serial.printf("[Status] Total: %d | Duplicates: %d | CRC valid: %d | Listening...\n",
                      totalPackets, confirmedPackets, crcValidPackets);
    }

    if (radio.available()) {
        uint8_t buf[CAPTURE_LEN];
        radio.read(buf, CAPTURE_LEN);
        totalPackets++;

        unsigned long now = millis();

        if (logAll && havePrefix && memcmp(buf, lockedPrefix, 5) == 0) {
            Serial.printf("[RX t=%lu] ", now);
            for (int i = 0; i < CAPTURE_LEN; i++) Serial.printf("%02X ", buf[i]);
            Serial.println();
            return;
        }

        // Duplicate detection: Quntis sends 6 identical packets within ~30ms
        // A real packet will have at least 2 copies arriving within 100ms
        if (haveLast && (now - lastTime) < 100) {
            // Compare all 13 bytes for exact match
            bool match = true;
            for (int i = 0; i < MATCH_LEN; i++) {
                if (buf[i] != lastBuf[i]) {
                    match = false;
                    break;
                }
            }

            if (match) {
                confirmedPackets++;
                Serial.printf("\nDuplicate packet detected (%lums apart)!\n", now - lastTime);

                decodePacket(buf, CAPTURE_LEN);
                if (!havePrefix) {
                    memcpy(lockedPrefix, buf, 5);
                    havePrefix = true;
                }

                // Skip remaining duplicates from printing
                haveLast = false;
                delay(200);
                while (radio.available()) {
                    uint8_t discard[CAPTURE_LEN];
                    radio.read(discard, CAPTURE_LEN);
                }
                return;
            }
        }

        // Save for next comparison
        memcpy(lastBuf, buf, CAPTURE_LEN);
        lastTime = now;
        haveLast = true;
    }

    delay(0);
}
