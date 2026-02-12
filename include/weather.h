#pragma once
#include <cstdint>

struct WeatherData {
    uint16_t device_id;
    float temperature_c;
    int humidity;
    float rain_mm;
    float wind_speed_kmh;
    int wind_dir_deg;
    // UV/Lux model fields (zero if basic model)
    int uv_index;
    int light_lux;
    int battery_ok;
    int counter;
    bool has_uv_lux;
    bool valid;
    bool checksum_ok;
    unsigned long timestamp_ms;
};
