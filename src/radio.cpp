// SX1262 FSK Radio configuration for Holman WS5029 reception
// Uses RadioLib with the Wio-SX1262 B2B connector on XIAO ESP32S3

#include "radio.h"
#include <RadioLib.h>
#include <SPI.h>

// Pin mapping from platformio.ini build flags
// NSS=41, DIO1=39, RESET=42, BUSY=40, ANT_SW=38
// SPI: MOSI=9, MISO=8, SCK=7

static SPIClass radioSPI(FSPI);
static SX1262 radio = new Module(LORA_NSS, LORA_DIO1, LORA_RESET, LORA_BUSY, radioSPI);

// Flag set by ISR when packet received
static volatile bool packetReceived = false;

// Track desired packet length (RadioLib's startReceive resets it to 255)
static size_t currentPacketLen = 18;

#if defined(ESP32)
IRAM_ATTR
#endif
static void onReceive(void)
{
    packetReceived = true;
}

bool radio_init()
{
    // Initialize SPI with correct pins for the B2B connector
    radioSPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_NSS);

    Serial.println("[RADIO] Initializing SX1262...");

    // Initialize SX1262 in FSK mode
    // WS5029: FSK PCM, 10 kbps, 917 MHz
    // Using wider bandwidth (156.2 kHz) for initial testing to be more tolerant
    // of frequency deviation mismatches.
    // Parameters: freq(MHz), bitRate(kbps), freqDev(kHz), rxBW(kHz), power(dBm), preambleLen(bits)
    int state = radio.beginFSK(
        RF_FREQUENCY,   // 917.0 MHz
        RF_BITRATE,     // 10.0 kbps
        RF_DEVIATION,   // 25.0 kHz frequency deviation
        156.2,          // Wide RX bandwidth for initial testing
        10,             // output power (irrelevant for RX, but required)
        16,             // preamble length in bits (shorter = more tolerant)
        1.8,            // TCXO voltage (Wio-SX1262 uses 1.8V TCXO)
        false           // use LDO regulator
    );

    if (state != RADIOLIB_ERR_NONE) {
        Serial.printf("[RADIO] beginFSK failed, code %d\n", state);
        return false;
    }
    Serial.println("[RADIO] FSK mode initialized");

    // Configure the antenna switch pin (DIO2 controls RF switch on Wio-SX1262)
    state = radio.setDio2AsRfSwitch(true);
    if (state != RADIOLIB_ERR_NONE) {
        Serial.printf("[RADIO] setDio2AsRfSwitch failed, code %d\n", state);
        return false;
    }
    Serial.println("[RADIO] DIO2 RF switch enabled");

    // Set sync word to match WS5029 header: 0x98F3A5
    uint8_t syncWord[] = {0x98, 0xF3, 0xA5};
    state = radio.setSyncWord(syncWord, sizeof(syncWord));
    if (state != RADIOLIB_ERR_NONE) {
        Serial.printf("[RADIO] setSyncWord failed, code %d\n", state);
        return false;
    }
    Serial.println("[RADIO] Sync word set to 0x98F3A5");

    // Set data shaping to none (NRZ)
    state = radio.setDataShaping(RADIOLIB_SHAPING_NONE);
    if (state != RADIOLIB_ERR_NONE) {
        Serial.printf("[RADIO] setDataShaping failed, code %d\n", state);
        return false;
    }

    // Set encoding to NRZ (no Manchester, no whitening)
    state = radio.setEncoding(RADIOLIB_ENCODING_NRZ);
    if (state != RADIOLIB_ERR_NONE) {
        Serial.printf("[RADIO] setEncoding failed, code %d\n", state);
        return false;
    }

    // Fixed packet length mode - we expect 18 bytes after sync word
    state = radio.fixedPacketLengthMode(18);
    if (state != RADIOLIB_ERR_NONE) {
        Serial.printf("[RADIO] fixedPacketLengthMode failed, code %d\n", state);
        return false;
    }
    Serial.println("[RADIO] Fixed packet length: 18 bytes");

    // Disable CRC (we handle checksum ourselves)
    state = radio.setCRC(0);
    if (state != RADIOLIB_ERR_NONE) {
        Serial.printf("[RADIO] setCRC failed, code %d\n", state);
        return false;
    }

    // Note: Preamble detector uses the length set in beginFSK (16 bits = 2 bytes of 0xAA)

    // Set up interrupt on DIO1 for packet reception
    radio.setPacketReceivedAction(onReceive);

    // Start receiving
    state = radio.startReceive();
    if (state != RADIOLIB_ERR_NONE) {
        Serial.printf("[RADIO] startReceive failed, code %d\n", state);
        return false;
    }

    Serial.printf("[RADIO] Listening on %.1f MHz FSK (BW: 156.2 kHz, BR: %.1f kbps, Dev: %.1f kHz)\n",
                  (float)RF_FREQUENCY, (float)RF_BITRATE, (float)RF_DEVIATION);
    return true;
}

bool radio_receive(uint8_t *buf, size_t max_len, size_t &len)
{
    if (!packetReceived) {
        return false;
    }
    packetReceived = false;

    size_t pkt_len = radio.getPacketLength();
    if (pkt_len == 0 || pkt_len > max_len) {
        radio.startReceive();
        return false;
    }

    int state = radio.readData(buf, pkt_len);
    if (state != RADIOLIB_ERR_NONE) {
        Serial.printf("[RADIO] readData failed, code %d\n", state);
        radio.startReceive();
        return false;
    }

    len = pkt_len;

    float rssi = radio.getRSSI();
    Serial.printf("[RADIO] Packet received (%d bytes, RSSI: %.1f dBm): ", (int)len, rssi);
    for (size_t i = 0; i < len; i++) {
        Serial.printf("%02X ", buf[i]);
    }
    Serial.println();

    return true;
}

void radio_start_receive()
{
    radio.startReceive();
}

float radio_get_rssi()
{
    // false = instantaneous RSSI via GetRssiInst command (not from last packet)
    return radio.getRSSI(false);
}

void radio_configure_raw(size_t packet_len)
{
    // Disable sync word so we capture everything after preamble detection
    uint8_t empty[] = {0x00};
    radio.setSyncWord(empty, 0);
    radio.fixedPacketLengthMode(packet_len);
    radio.setPacketReceivedAction(onReceive);
    radio.startReceive();
}

void radio_configure_decode()
{
    // Restore sync word and packet length for normal WS5029 decoding
    uint8_t syncWord[] = {0x98, 0xF3, 0xA5};
    radio.setSyncWord(syncWord, sizeof(syncWord));
    radio.fixedPacketLengthMode(18);
    radio.setPacketReceivedAction(onReceive);
    radio.startReceive();
}

float radio_get_packet_rssi()
{
    return radio.getRSSI();
}

bool radio_set_deviation(float dev_khz)
{
    int state = radio.setFrequencyDeviation(dev_khz);
    return state == RADIOLIB_ERR_NONE;
}

void radio_start_receive_all_irq()
{
    // Go to STDBY first so we can safely set packet params.
    // SX1262 requires STDBY mode for SetPacketParams.
    radio.standby();
    radio.fixedPacketLengthMode(currentPacketLen);

    // Enable ALL IRQ flags so we can poll for preamble, sync, rxdone, etc.
    uint32_t allFlags = (1UL << 1) | (1UL << 2) | (1UL << 3) |
                        (1UL << 6) | (1UL << 9);
    uint32_t dio1Mask = allFlags;
    radio.startReceive(0, allFlags, dio1Mask);
}

uint32_t radio_get_irq_flags()
{
    return radio.getIrqFlags();
}

void radio_clear_all_irq()
{
    radio.clearIrqFlags(0xFFFFFFFF);
}

void radio_clear_irq(uint32_t flags)
{
    radio.clearIrqFlags(flags);
}

bool radio_read_data(uint8_t *buf, size_t max_len, size_t &len)
{
    size_t pkt_len = radio.getPacketLength();
    if (pkt_len == 0) {
        Serial.println("[RADIO] read_data: pkt_len=0");
        return false;
    }

    // Cap at buffer size if RadioLib reports more than expected
    size_t read_len = (pkt_len > max_len) ? max_len : pkt_len;

    int state = radio.readData(buf, read_len);
    if (state != RADIOLIB_ERR_NONE) {
        Serial.printf("[RADIO] readData failed, code %d (pkt_len=%d)\n", state, (int)pkt_len);
        return false;
    }
    len = read_len;
    return true;
}

bool radio_reinit(float bitrate, float deviation, float rxBandwidth,
                  const uint8_t *syncWord, size_t syncLen, size_t packetLen,
                  uint16_t preambleLen)
{
    // Full re-init with new FSK parameters
    int state = radio.beginFSK(
        RF_FREQUENCY,   // 917.0 MHz
        bitrate,        // kbps
        deviation,      // kHz
        rxBandwidth,    // kHz
        10,             // output power (irrelevant for RX)
        preambleLen,    // preamble length in bits (0 = disable detection)
        1.8,            // TCXO voltage (Wio-SX1262)
        false           // use LDO regulator
    );
    if (state != RADIOLIB_ERR_NONE) {
        Serial.printf("[RADIO] beginFSK failed, code %d\n", state);
        return false;
    }

    state = radio.setDio2AsRfSwitch(true);
    if (state != RADIOLIB_ERR_NONE) {
        Serial.printf("[RADIO] setDio2AsRfSwitch failed, code %d\n", state);
        return false;
    }

    state = radio.setSyncWord(const_cast<uint8_t*>(syncWord), syncLen);
    if (state != RADIOLIB_ERR_NONE) {
        Serial.printf("[RADIO] setSyncWord failed, code %d\n", state);
        return false;
    }

    radio.setDataShaping(RADIOLIB_SHAPING_NONE);
    radio.setEncoding(RADIOLIB_ENCODING_NRZ);
    currentPacketLen = packetLen;
    radio.fixedPacketLengthMode(packetLen);
    radio.setCRC(0);

    radio.setPacketReceivedAction(onReceive);
    packetReceived = false;

    // startReceive() resets packet params, so we set packet length
    // BEFORE starting (we're already in STDBY after beginFSK).
    state = radio.startReceive();
    if (state != RADIOLIB_ERR_NONE) {
        Serial.printf("[RADIO] startReceive failed, code %d\n", state);
        return false;
    }

    return true;
}
