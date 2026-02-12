// WS5029 PCM decoder - ported from rtl_433/src/devices/holman_ws5029.c
// Original: Copyright (C) 2019 Ryan Mounce, 2023 Bruno OCTAU, Christian Zuckschwerdt
// License: GPLv2+

#include <Arduino.h>
#include "decoder.h"
#include <cstring>

static const int WIND_DIR_DEG[] = {
    0, 23, 45, 68, 90, 113, 135, 158,
    180, 203, 225, 248, 270, 293, 315, 338
};

// XOR all bytes together
static uint8_t xor_bytes(const uint8_t *buf, size_t len)
{
    uint8_t result = 0;
    for (size_t i = 0; i < len; i++) {
        result ^= buf[i];
    }
    return result;
}

// Reverse Galois LFSR digest (gen=0x00, key=0x31)
// Used as the checksum algorithm for WS5029 PCM packets
static uint8_t lfsr_digest8_reflect(const uint8_t *data, size_t len,
                                     uint8_t gen, uint8_t key)
{
    uint8_t sum = 0;
    for (size_t byte_idx = 0; byte_idx < len; byte_idx++) {
        uint8_t b = data[byte_idx];
        for (int bit = 0; bit < 8; bit++) {
            if (b & 0x80) {
                sum ^= key;
            }
            b <<= 1;
            if (key & 0x80) {
                key = (key << 1) ^ gen;
            } else {
                key <<= 1;
            }
        }
    }
    return sum;
}

WeatherData ws5029_decode(const uint8_t *b, size_t len)
{
    WeatherData wd = {};
    wd.valid = false;
    wd.checksum_ok = false;
    wd.timestamp_ms = millis();

    if (len < 8) {
        return wd;
    }

    // Parse fields from bytes 0-7 (reliably received even with weak signal)
    wd.device_id = (b[0] << 8) | b[1];
    int16_t temp_raw = (int16_t)((b[2] << 8) | (b[3] & 0xF0)); // sign-extended
    wd.temperature_c = (temp_raw >> 4) * 0.1f;
    wd.humidity = ((b[3] & 0x0F) << 4) | ((b[4] & 0xF0) >> 4);
    int rain_raw = ((b[4] & 0x0F) << 8) | b[5];
    wd.rain_mm = rain_raw * 0.79f;
    wd.wind_speed_kmh = (float)b[6];
    wd.wind_dir_deg = WIND_DIR_DEG[(b[7] & 0xF0) >> 4];
    wd.has_uv_lux = false;
    wd.battery_ok = 1;

    // Range validation on decoded fields
    if (wd.temperature_c < -40.0f || wd.temperature_c > 65.0f ||
        wd.humidity < 1 || wd.humidity > 100 ||
        wd.wind_speed_kmh > 200.0f) {
        return wd;
    }

    wd.valid = true;

    // Checksum verification (requires 13+ bytes)
    if (len >= 13) {
        uint8_t chk_digest = b[12];
        uint8_t chk_xor = xor_bytes(b, 12);
        uint8_t chk_expected = lfsr_digest8_reflect(&chk_xor, 1, 0x00, 0x31);
        wd.checksum_ok = (chk_expected == chk_digest);
    }

    return wd;
}
