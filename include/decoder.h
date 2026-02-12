#pragma once
#include "weather.h"
#include <cstdint>
#include <cstddef>

// Decode a raw packet payload (after sync word) into WeatherData.
// buf: pointer to payload bytes (after 0x98F3A5 sync)
// len: number of payload bytes received
// Returns WeatherData with .valid = true on success.
WeatherData ws5029_decode(const uint8_t *buf, size_t len);
