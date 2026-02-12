# Holman WS5029 ESP32 Receiver

Custom firmware to receive and decode **Holman WS5029** weather station data using a **Seeed XIAO ESP32S3** and **Wio-SX1262** LoRa module. Uploads to Weather Underground and serves a local web dashboard.

The WS5029 is an Australian 917MHz weather station sold by Bunnings. This project replaces the need for the indoor display unit by receiving the raw RF signal directly.

## Features

- Receives WS5029 packets at 917MHz via SX1262 FSK
- Decodes temperature, humidity, wind speed/direction, rainfall
- Uploads to **Weather Underground** (PWS protocol)
- **Web dashboard** at `http://<ip>/` with auto-refresh (dark theme, weather cards, log viewer)
- **JSON API** at `http://<ip>/json` for integration with Home Assistant, scripts, etc.
- Rain tracking: daily (resets at midnight via NTP) and hourly rolling window
- Wind gust tracking: max speed over last 10 minutes
- Telnet streaming on port 23 (serial mirror)
- mDNS: accessible at `holman.local`

## Hardware

| Part | Link |
|------|------|
| Seeed XIAO ESP32S3 | [Seeed Studio](https://www.seeedstudio.com/XIAO-ESP32S3-p-5627.html) |
| Wio-SX1262 for XIAO | [Seeed Studio](https://www.seeedstudio.com/Wio-SX1262-for-XIAO-p-6056.html) |

The Wio-SX1262 connects via the B2B (board-to-board) connector on the back of the XIAO. No soldering or wiring required.

### Pin Mapping (B2B connector)

These are configured in `platformio.ini` and are specific to the Wio-SX1262 + XIAO ESP32S3 combo:

| Function | GPIO |
|----------|------|
| NSS (CS) | 41 |
| DIO1 (IRQ) | 39 |
| RESET | 42 |
| BUSY | 40 |
| ANT_SW | 38 |
| MOSI | 9 |
| MISO | 8 |
| SCK | 7 |

Source: [RadioLib Discussion #1361](https://github.com/jgromes/RadioLib/discussions/1361)

## Building & Flashing

### Prerequisites

- [PlatformIO](https://platformio.org/) (CLI or VS Code extension)

### Setup

1. Clone this repo
2. Copy `credentials.ini.example` to `credentials.ini`
3. Edit `credentials.ini` with your WiFi and Weather Underground credentials:

```ini
[credentials]
wifi_ssid = your_wifi_ssid
wifi_pass = your_wifi_password
wu_station_id = your_wunderground_station_id
wu_station_key = your_wunderground_station_key
```

4. Build and upload:

```bash
pio run --target upload
```

5. Monitor serial output:

```bash
pio device monitor
```

### Weather Underground Setup

1. Create a free account at [wunderground.com](https://www.wunderground.com/)
2. Register a Personal Weather Station at [wunderground.com/member/devices](https://www.wunderground.com/member/devices)
3. Use the Station ID and Key in your `credentials.ini`

## How It Works

### Protocol Discovery

The Holman WS5029 (post-2017 models) transmits at **917.0 MHz** using **FSK modulation at 10 kbps** with **25 kHz deviation**.

Each transmission contains two back-to-back packets in different formats:

```
[Preamble AA AA AA AA AA AA] [63 CE 95] [16 bytes new format]
[Preamble AA AA AA AA AA AA] [98 F3 A5] [13 bytes old format]
```

The **old format** (sync word `98 F3 A5`) matches the well-documented [rtl_433 holman_ws5029 decoder](https://github.com/merbanan/rtl_433/blob/master/src/devices/holman_ws5029.c). The **new format** (sync word `63 CE 95`) is undocumented.

This firmware syncs on `63 CE 95` and captures 48 bytes, which is enough to include the old-format packet that follows. It then searches the buffer for `98 F3 A5` and decodes the old-format payload using the known field layout.

### Packet Format (old format, 13 bytes after sync)

| Bytes | Field |
|-------|-------|
| 0-1 | Device ID |
| 2-3 | Temperature (raw, `* 0.1` for Celsius) |
| 3-4 | Humidity (split across nibbles) |
| 4-5 | Rain (raw, `* 0.79` for mm, cumulative total) |
| 6 | Wind speed (km/h) |
| 7 | Wind direction (4-bit index into 16-point compass) |
| 12 | Checksum (LFSR) |

### Checksum Handling

The old-format payload sits at the end of the dual transmission, so bytes 8-12 are occasionally corrupted. The decoder validates weather data (bytes 0-7) using range checks and treats the checksum as informational. Successfully verified packets show `[WX]` in the log; range-validated-only packets show `[WX~]`.

## Gotchas

### rtl_433_ESP does NOT support SX1262

If you're here looking to use [rtl_433_ESP](https://github.com/NorthernMan54/rtl_433_ESP) or [OpenMQTTGateway](https://github.com/1technophile/OpenMQTTGateway) with an SX1262 module: **it won't work**. Those projects only support CC1101 and SX1276/SX1278. This project uses [RadioLib](https://github.com/jgromes/RadioLib) to drive the SX1262 directly.

### RadioLib `startReceive()` resets packet length

Calling `startReceive()` on the SX1262 resets the payload length to 255 bytes. You must call `standby()` then `fixedPacketLengthMode(len)` before each `startReceive()` to maintain the correct capture size.

### Post-2017 WS5029 uses a different sync word

Older WS5029 units use sync word `98 F3 A5`. Post-2017 units transmit `63 CE 95` first (new format) followed by `98 F3 A5` (old format). If you only listen for `98 F3 A5`, you'll catch the preamble but the sync correlator gets disrupted by the new-format data that precedes it.

### Rain is cumulative

The station reports total rainfall since its last power cycle, not incremental rain. This firmware tracks deltas for Weather Underground's `rainin` (hourly) and `dailyrainin` (since midnight, using NTP).

### Battery operation

The XIAO ESP32S3 has built-in LiPo charging via the BAT+/BAT- pads. A 1S LiPo cell with a BMS board for undervoltage protection works well. Note that USB power banks may shut off due to the ESP32's low current draw (~80mA).

## JSON API

`GET http://<ip>/json` returns:

```json
{
  "temp_c": 34.1,
  "humidity": 52,
  "wind_kmh": 2.0,
  "wind_dir": 270,
  "wind_gust_kmh": 5.0,
  "wind_gust_dir": 90,
  "rain_total_mm": 146.2,
  "rain_daily_mm": 0.0,
  "rain_hourly_mm": 0.0,
  "rssi": -116.5,
  "packets": 42,
  "last_update_s": 11,
  "uptime_s": 3600,
  "checksum_ok": false
}
```

## License

MIT
