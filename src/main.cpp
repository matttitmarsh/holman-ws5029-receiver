// Holman WS5029 Weather Station Receiver
// Hardware: Seeed XIAO ESP32S3 + Wio-SX1262
//
// Discovered: Post-2017 WS5029 uses sync word 0x63CE95 (not 0x98F3A5)
// WiFi TCP streaming + Weather Underground upload.

#include <Arduino.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <time.h>
#include "radio.h"
#include "decoder.h"
#include "weather.h"

// --- Log buffer (circular, last 40 lines) ---
static const int LOG_LINES = 40;
static const int LOG_LINE_LEN = 140;
static char logBuf[LOG_LINES][LOG_LINE_LEN];
static int logHead = 0;
static int logCount = 0;
static char logLineBuf[LOG_LINE_LEN];
static int logLinePos = 0;

static void logPushLine(const char *line)
{
    strncpy(logBuf[logHead], line, LOG_LINE_LEN - 1);
    logBuf[logHead][LOG_LINE_LEN - 1] = '\0';
    logHead = (logHead + 1) % LOG_LINES;
    if (logCount < LOG_LINES) logCount++;
}

// --- WiFi TCP streaming ---
static WiFiServer tcpServer(23);
static WiFiClient tcpClient;

class DualPrint : public Print {
public:
    size_t write(uint8_t b) override {
        Serial.write(b);
        if (tcpClient && tcpClient.connected()) tcpClient.write(b);
        // Buffer lines for log
        if (b == '\n') {
            logLineBuf[logLinePos] = '\0';
            if (logLinePos > 0) logPushLine(logLineBuf);
            logLinePos = 0;
        } else if (b != '\r' && logLinePos < LOG_LINE_LEN - 1) {
            logLineBuf[logLinePos++] = (char)b;
        }
        return 1;
    }
    size_t write(const uint8_t *buf, size_t size) override {
        for (size_t i = 0; i < size; i++) write(buf[i]);
        return size;
    }
};

static DualPrint out;

// --- Web server ---
static WebServer webServer(80);
static WeatherData lastWx = {};
static float lastRssi = 0;
static unsigned long lastWxTime = 0;

void wifiSetup()
{
    out.println("[WIFI] Connecting...");
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    int attempts = 0;
    while (WiFi.status() != WL_CONNECTED && attempts < 20) {
        delay(500);
        out.print(".");
        attempts++;
    }
    if (WiFi.status() == WL_CONNECTED) {
        out.printf("\n[WIFI] IP: %s\n", WiFi.localIP().toString().c_str());
        MDNS.begin("holman");
        tcpServer.begin();
        out.printf("[WIFI] telnet %s\n", WiFi.localIP().toString().c_str());
    } else {
        out.println("\n[WIFI] Failed - USB serial only");
    }
}

void wifiCheck()
{
    if (!tcpClient || !tcpClient.connected()) {
        WiFiClient c = tcpServer.available();
        if (c) {
            tcpClient = c;
            out.println("[WIFI] Client connected!");
        }
    }
}

// --- Rain tracking ---
// Station reports cumulative total rain (mm).
// WU needs: rainin (last hour, inches) and dailyrainin (since midnight, inches).

static float rainDayStart = -1;    // rain_mm total at start of current day
static int rainLastDay = -1;       // tm_yday of last reading

struct RainSample {
    unsigned long ms;
    float total_mm;
};
static const int RAIN_HIST_SIZE = 120;
static RainSample rainHist[RAIN_HIST_SIZE];
static int rainHistHead = 0;
static int rainHistCount = 0;

static void rainRecord(float total_mm)
{
    // Day change detection via NTP
    struct tm ti;
    if (getLocalTime(&ti, 0)) {
        if (rainLastDay < 0) {
            rainDayStart = total_mm;
        } else if (ti.tm_yday != rainLastDay) {
            rainDayStart = total_mm;
            out.printf("[RAIN] New day, daily reset (baseline: %.1fmm)\n", total_mm);
        }
        rainLastDay = ti.tm_yday;
    } else if (rainDayStart < 0) {
        // No NTP yet, use first reading as baseline
        rainDayStart = total_mm;
    }

    // Circular buffer
    rainHist[rainHistHead] = { millis(), total_mm };
    rainHistHead = (rainHistHead + 1) % RAIN_HIST_SIZE;
    if (rainHistCount < RAIN_HIST_SIZE) rainHistCount++;
}

static float rainGetDaily_mm()
{
    if (rainHistCount == 0 || rainDayStart < 0) return 0;
    int latest = (rainHistHead - 1 + RAIN_HIST_SIZE) % RAIN_HIST_SIZE;
    float delta = rainHist[latest].total_mm - rainDayStart;
    return (delta > 0) ? delta : 0;
}

static float rainGetHourly_mm()
{
    if (rainHistCount < 2) return 0;
    int latest = (rainHistHead - 1 + RAIN_HIST_SIZE) % RAIN_HIST_SIZE;
    unsigned long now = rainHist[latest].ms;

    // Walk oldest→newest, find last sample >= 60 min old as baseline
    float baseline = -1;
    for (int i = 0; i < rainHistCount - 1; i++) {
        int idx = (rainHistHead - rainHistCount + i + RAIN_HIST_SIZE) % RAIN_HIST_SIZE;
        if (now - rainHist[idx].ms >= 3600000UL) {
            baseline = rainHist[idx].total_mm;
        } else {
            break;
        }
    }

    // If we haven't been running for an hour, use oldest sample
    if (baseline < 0) {
        int oldest = (rainHistHead - rainHistCount + RAIN_HIST_SIZE) % RAIN_HIST_SIZE;
        baseline = rainHist[oldest].total_mm;
    }

    float delta = rainHist[latest].total_mm - baseline;
    return (delta > 0) ? delta : 0;
}

static const float MM_TO_IN = 0.0393701f;

// --- Wind gust tracking (max speed in last 10 minutes) ---

struct WindSample {
    unsigned long ms;
    float speed_kmh;
    int dir_deg;
};
static const int WIND_HIST_SIZE = 20;
static WindSample windHist[WIND_HIST_SIZE];
static int windHistHead = 0;
static int windHistCount = 0;

static void windRecord(float speed_kmh, int dir_deg)
{
    windHist[windHistHead] = { millis(), speed_kmh, dir_deg };
    windHistHead = (windHistHead + 1) % WIND_HIST_SIZE;
    if (windHistCount < WIND_HIST_SIZE) windHistCount++;
}

static float gustGetSpeed_kmh()
{
    if (windHistCount == 0) return 0;
    unsigned long now = millis();
    float maxSpeed = 0;
    for (int i = 0; i < windHistCount; i++) {
        int idx = (windHistHead - windHistCount + i + WIND_HIST_SIZE) % WIND_HIST_SIZE;
        if (now - windHist[idx].ms <= 600000UL) { // last 10 minutes
            if (windHist[idx].speed_kmh > maxSpeed)
                maxSpeed = windHist[idx].speed_kmh;
        }
    }
    return maxSpeed;
}

static int gustGetDir()
{
    if (windHistCount == 0) return 0;
    unsigned long now = millis();
    float maxSpeed = 0;
    int maxDir = 0;
    for (int i = 0; i < windHistCount; i++) {
        int idx = (windHistHead - windHistCount + i + WIND_HIST_SIZE) % WIND_HIST_SIZE;
        if (now - windHist[idx].ms <= 600000UL) {
            if (windHist[idx].speed_kmh > maxSpeed) {
                maxSpeed = windHist[idx].speed_kmh;
                maxDir = windHist[idx].dir_deg;
            }
        }
    }
    return maxDir;
}

// --- Weather Underground upload ---

static void wuUpload(const WeatherData &wd, float dailyRainMm, float hourlyRainMm)
{
    if (WiFi.status() != WL_CONNECTED) return;

    // Convert units: WU expects Fahrenheit, mph, inches
    float tempF = wd.temperature_c * 9.0f / 5.0f + 32.0f;
    float windMph = wd.wind_speed_kmh * 0.621371f;
    float gustMph = gustGetSpeed_kmh() * 0.621371f;
    int gustDir = gustGetDir();
    float dailyIn = dailyRainMm * MM_TO_IN;
    float hourlyIn = hourlyRainMm * MM_TO_IN;

    char url[600];
    snprintf(url, sizeof(url),
        "https://weatherstation.wunderground.com/weatherstation/updateweatherstation.php"
        "?ID=%s&PASSWORD=%s&dateutc=now"
        "&tempf=%.1f&humidity=%d&windspeedmph=%.1f&winddir=%d"
        "&windgustmph=%.1f&windgustdir=%d"
        "&dailyrainin=%.2f&rainin=%.2f"
        "&action=updateraw",
        WU_STATION_ID, WU_STATION_KEY,
        tempF, wd.humidity, windMph, wd.wind_dir_deg,
        gustMph, gustDir,
        dailyIn, hourlyIn);

    HTTPClient http;
    http.begin(url);
    int code = http.GET();
    if (code == 200) {
        out.printf("[WU] Upload OK (%.1fF %d%% gust:%.1fmph)\n", tempF, wd.humidity, gustMph);
    } else {
        out.printf("[WU] Upload failed: %d\n", code);
    }
    http.end();
}

static int packetCount = 0;

// --- Web handlers ---

static const char *windDirStr(int deg)
{
    if (deg < 0) return "?";
    static const char *dirs[] = {
        "N","NNE","NE","ENE","E","ESE","SE","SSE",
        "S","SSW","SW","WSW","W","WNW","NW","NNW"
    };
    return dirs[((deg + 11) / 22) % 16];
}

static void handleRoot()
{
    unsigned long ago = lastWxTime ? (millis() - lastWxTime) / 1000 : 0;
    unsigned long upSec = millis() / 1000;

    String html = "<!DOCTYPE html><html><head><meta charset='utf-8'>"
        "<meta name='viewport' content='width=device-width,initial-scale=1'>"
        "<meta http-equiv='refresh' content='10'>"
        "<title>Holman WS5029</title>"
        "<style>"
        "body{font-family:system-ui,sans-serif;background:#1a1a2e;color:#e0e0e0;margin:0;padding:20px}"
        "h1{color:#0f3460;background:#e0e0e0;padding:12px 20px;border-radius:8px;margin:0 0 16px;font-size:1.3em}"
        ".grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(140px,1fr));gap:12px;margin-bottom:16px}"
        ".card{background:#16213e;border-radius:8px;padding:16px;text-align:center}"
        ".card .val{font-size:2em;font-weight:bold;color:#e94560}"
        ".card .lbl{font-size:0.8em;color:#8899aa;margin-top:4px}"
        ".log{background:#0a0a1a;border-radius:8px;padding:12px;font-family:monospace;font-size:0.8em;"
        "white-space:pre-wrap;word-break:break-all;max-height:400px;overflow-y:auto;line-height:1.4}"
        ".status{font-size:0.85em;color:#8899aa;margin-bottom:12px}"
        "</style></head><body>";

    html += "<h1>Holman WS5029 Receiver</h1>";

    // Status bar
    html += "<div class='status'>";
    char tmp[128];
    snprintf(tmp, sizeof(tmp), "Packets: %d | RSSI: %.1f dBm | Uptime: %lum %lus",
             packetCount, lastRssi, upSec / 60, upSec % 60);
    html += tmp;
    if (lastWxTime) {
        snprintf(tmp, sizeof(tmp), " | Last update: %lus ago", ago);
        html += tmp;
    }
    html += "</div>";

    // Weather cards
    html += "<div class='grid'>";
    if (lastWx.valid) {
        snprintf(tmp, sizeof(tmp), "<div class='card'><div class='val'>%.1f&deg;C</div><div class='lbl'>Temperature</div></div>", lastWx.temperature_c);
        html += tmp;
        snprintf(tmp, sizeof(tmp), "<div class='card'><div class='val'>%d%%</div><div class='lbl'>Humidity</div></div>", lastWx.humidity);
        html += tmp;
        snprintf(tmp, sizeof(tmp), "<div class='card'><div class='val'>%.0f</div><div class='lbl'>Wind km/h</div></div>", lastWx.wind_speed_kmh);
        html += tmp;
        snprintf(tmp, sizeof(tmp), "<div class='card'><div class='val'>%.1f</div><div class='lbl'>Gust km/h (10m)</div></div>", gustGetSpeed_kmh());
        html += tmp;
        snprintf(tmp, sizeof(tmp), "<div class='card'><div class='val'>%s</div><div class='lbl'>Wind Dir (%d&deg;)</div></div>", windDirStr(lastWx.wind_dir_deg), lastWx.wind_dir_deg);
        html += tmp;
        snprintf(tmp, sizeof(tmp), "<div class='card'><div class='val'>%.1f</div><div class='lbl'>Rain mm (total)</div></div>", lastWx.rain_mm);
        html += tmp;
        snprintf(tmp, sizeof(tmp), "<div class='card'><div class='val'>%.1f</div><div class='lbl'>Rain mm (today)</div></div>", rainGetDaily_mm());
        html += tmp;
        snprintf(tmp, sizeof(tmp), "<div class='card'><div class='val'>%.1f</div><div class='lbl'>Rain mm (1hr)</div></div>", rainGetHourly_mm());
        html += tmp;
    } else {
        html += "<div class='card'><div class='val'>--</div><div class='lbl'>Waiting for data...</div></div>";
    }
    html += "</div>";

    // Log
    html += "<div class='log'>";
    for (int i = 0; i < logCount; i++) {
        int idx = (logHead - logCount + i + LOG_LINES) % LOG_LINES;
        html += logBuf[idx];
        html += "\n";
    }
    html += "</div>";

    html += "</body></html>";
    webServer.send(200, "text/html", html);
}

static void handleJson()
{
    unsigned long ago = lastWxTime ? (millis() - lastWxTime) / 1000 : 0;
    char json[600];
    snprintf(json, sizeof(json),
        "{\"temp_c\":%.1f,\"humidity\":%d,\"wind_kmh\":%.1f,\"wind_dir\":%d,"
        "\"wind_gust_kmh\":%.1f,\"wind_gust_dir\":%d,"
        "\"rain_total_mm\":%.1f,\"rain_daily_mm\":%.1f,\"rain_hourly_mm\":%.1f,"
        "\"rssi\":%.1f,\"packets\":%d,\"last_update_s\":%lu,\"uptime_s\":%lu,"
        "\"checksum_ok\":%s}",
        lastWx.temperature_c, lastWx.humidity, lastWx.wind_speed_kmh, lastWx.wind_dir_deg,
        gustGetSpeed_kmh(), gustGetDir(),
        lastWx.rain_mm, rainGetDaily_mm(), rainGetHourly_mm(),
        lastRssi, packetCount, ago, millis() / 1000,
        lastWx.checksum_ok ? "true" : "false");
    webServer.send(200, "application/json", json);
}

// --- Packet reception ---

void setup()
{
    Serial.begin(115200);
    unsigned long start = millis();
    while (!Serial && (millis() - start < 3000)) delay(10);

    out.println();
    out.println("==========================================");
    out.println("Holman WS5029 Receiver");
    out.println("Sync: 63 CE 95 | 10kbps FSK | 917MHz");
    out.println("==========================================");
    out.println();

    wifiSetup();

    // NTP for daily rain reset at midnight (AEST UTC+10, QLD no DST)
    if (WiFi.status() == WL_CONNECTED) {
        configTime(10 * 3600, 0, "pool.ntp.org", "time.google.com");
        out.println("[NTP] Time sync started (AEST UTC+10)");

        webServer.on("/", handleRoot);
        webServer.on("/json", handleJson);
        webServer.begin();
        out.printf("[HTTP] Dashboard: http://%s/\n", WiFi.localIP().toString().c_str());
    }

    if (!radio_init()) {
        out.println("[FATAL] Radio init failed!");
        while (true) delay(1000);
    }

    // Configure with the CORRECT sync word for post-2017 WS5029
    // Discovered via raw capture: 0x63CE95
    // Station transmits dual format: 63CE95 (new, 16B) then 98F3A5 (old, 13B)
    // We capture 48 bytes to include both formats, then decode the old format
    uint8_t syncWord[] = {0x63, 0xCE, 0x95};
    if (!radio_reinit(10.0, 25.0, 156.2, syncWord, 3, 48, 16)) {
        out.println("[FATAL] Radio reinit failed!");
        while (true) delay(1000);
    }

    out.println("[RADIO] Configured: sync=63CE95, 48-byte capture");
    out.println("[RADIO] Listening for WS5029 packets...");
    out.println();

    radio_start_receive_all_irq();
}

void loop()
{
    wifiCheck();
    webServer.handleClient();

    uint32_t irq = radio_get_irq_flags();

    if (irq) {
        bool terminal = false;

        if (irq & (1UL << 2)) { // PREAMBLE
            float rssi = radio_get_rssi();
            if (rssi > -105) {
                out.printf("[RX] Preamble (RSSI: %.1f)\n", rssi);
            }
        }
        if (irq & (1UL << 3)) { // SYNC
            out.println("[RX] Sync matched!");
        }
        if (irq & (1UL << 1)) { // RX_DONE
            float rssi = radio_get_packet_rssi();
            uint8_t buf[64];
            size_t len = 0;

            if (radio_read_data(buf, sizeof(buf), len)) {
                packetCount++;

                // Print raw hex (first 32 bytes to keep output manageable)
                size_t printLen = (len > 32) ? 32 : len;
                out.printf("[RX] #%d RSSI:%.1f (%d bytes): ", packetCount, rssi, (int)len);
                for (size_t i = 0; i < printLen; i++) out.printf("%02X ", buf[i]);
                if (len > 32) out.print("...");
                out.println();

                // Search for old-format sync word (98F3A5) in buffer
                // Station transmits: [63CE95][new 16B][AA preamble][98F3A5][old 13B]
                int oldOffset = -1;
                for (size_t i = 0; i + 15 < len; i++) {
                    if (buf[i] == 0x98 && buf[i+1] == 0xF3 && buf[i+2] == 0xA5) {
                        oldOffset = i + 3;
                        break;
                    }
                }

                if (oldOffset >= 0 && (int)(len - oldOffset) >= 8) {
                    size_t oldLen = len - oldOffset;
                    if (oldLen > 13) oldLen = 13;
                    WeatherData wd = ws5029_decode(&buf[oldOffset], oldLen);
                    if (wd.valid) {
                        lastWx = wd;
                        lastRssi = rssi;
                        lastWxTime = millis();
                        rainRecord(wd.rain_mm);
                        windRecord(wd.wind_speed_kmh, wd.wind_dir_deg);
                        float dailyMm = rainGetDaily_mm();
                        float hourlyMm = rainGetHourly_mm();
                        float gustKmh = gustGetSpeed_kmh();
                        out.printf("[WX%s] Temp:%.1fC Hum:%d%% Wind:%.1fkm/h Gust:%.1fkm/h Dir:%d Rain:%.1fmm (day:%.1f hr:%.1f)\n",
                                   wd.checksum_ok ? "" : "~",
                                   wd.temperature_c, wd.humidity,
                                   wd.wind_speed_kmh, gustKmh, wd.wind_dir_deg,
                                   wd.rain_mm, dailyMm, hourlyMm);
                        wuUpload(wd, dailyMm, hourlyMm);
                    } else {
                        out.printf("[WX] Decode failed (range check)\n");
                    }
                } else {
                    out.printf("[WX] Old sync (98F3A5) not found in %d bytes\n", (int)len);
                }
            } else {
                out.println("[RX] read_data failed");
            }
            terminal = true;
        }
        if (irq & (1UL << 6)) { // CRC_ERR
            out.println("[RX] CRC error");
            terminal = true;
        }
        if (irq & (1UL << 9)) { // TIMEOUT
            terminal = true;
        }

        radio_clear_irq(irq);
        if (terminal) {
            radio_start_receive_all_irq();
        }
    }

    // Heartbeat every 60s
    static unsigned long lastHeartbeat = 0;
    if (millis() - lastHeartbeat > 60000) {
        lastHeartbeat = millis();
        out.printf("[STATUS] %d packets | RSSI: %.1f | WiFi: %s\n",
                   packetCount, radio_get_rssi(),
                   WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString().c_str() : "disconnected");
    }
}
