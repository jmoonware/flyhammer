#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Adafruit_BME280.h>
#include <esp_task_wdt.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <math.h>
#include <string.h>
#include "protocol.h"
#include "/home/jmoon/Arduino/libraries/local/wifi_flyhammer_harvest.h"

// Arduino-ESP32 3.x (ESP-IDF 5.x)
#define SKETCH_VERSION "1.0.0"
#define WATCHDOG_TIMEOUT_S 10
#define BME_DEFAULT_UPDATE_S 60
#define WIFI_CHECK_MS 60000UL
#define I2C_SDA_PIN 16
#define I2C_SCL_PIN 17
#define RGB_LED_PIN 21
#define LED_BRIGHTNESS 32
#define LED_PERIOD_MS 1000UL
#define LED_PULSE_MS 80UL
#define LED_GAP_MS 40UL
#define UDP_RETRY_MS 1000UL
#define REBOOT_DELAY_MS 150UL

static_assert(sizeof(SKETCH_VERSION) - 1 <= VERSION_STRLEN,
              "SKETCH_VERSION must be at most 9 ASCII characters");
static_assert(BME_DEFAULT_UPDATE_S >= 1 && BME_DEFAULT_UPDATE_S <= MAX_UPDATE_S,
              "Invalid default BME update interval");
static_assert(WATCHDOG_TIMEOUT_S > 0, "Watchdog timeout must be positive");

const IPAddress localIP(192, 168, 1, 9);
const IPAddress gateway(192, 168, 1, 1);
const IPAddress subnet(255, 255, 255, 0);
const IPAddress dns(192, 168, 1, 2);

WiFiUDP udp;
Adafruit_BME280 bme;

struct BmeSample {
    int16_t t10;   // 0.1 deg C, signed
    uint16_t h10;  // 0.1 %RH
    uint16_t p10;  // 0.1 mmHg
    bool valid;
};

static BmeSample lastSample = {};
static bool i2cReady = false;
static bool bmeReady = false;
static uint8_t bmeAddress = 0;
static uint16_t updateTimeS = BME_DEFAULT_UPDATE_S;
static uint16_t deviceErrors = 0;
static uint32_t packetCount = 0;
static uint32_t lastBmeMs = 0;
static uint32_t lastWiFiCheckMs = 0;
static uint32_t lastUdpAttemptMs = 0;
static bool wifiWasConnected = false;
static bool wifiConfigured = false;
static bool udpReady = false;
static bool rebootPending = false;
static uint32_t rebootRequestedMs = 0;

enum LedState : uint8_t { LED_OFF, LED_GREEN, LED_GAP, LED_RED };
static LedState ledState = LED_OFF;
static uint32_t ledCycleMs = 0;
static uint32_t ledStateMs = 0;

bool elapsed(uint32_t now, uint32_t then, uint32_t interval) {
    return uint32_t(now - then) >= interval; // millis() rollover safe
}

uint32_t uptimeSeconds() {
    // Unlike millis(), esp_timer_get_time() does not wrap after 49.7 days.
    return uint32_t(esp_timer_get_time() / 1000000LL);
}

void setError(uint16_t flag) {
    deviceErrors |= flag;
}

void watchdogCheck(esp_err_t result) {
    if (result != ESP_OK) {
        Serial.printf("Watchdog API error: %s\n", esp_err_to_name(result));
        delay(100);
        ESP.restart(); // Never continue without the requested watchdog.
    }
}

void initWatchdog() {
    esp_task_wdt_config_t config = {};
    config.timeout_ms = WATCHDOG_TIMEOUT_S * 1000UL;
    config.idle_core_mask = (1U << portNUM_PROCESSORS) - 1U;
    config.trigger_panic = true;
    esp_err_t result = esp_task_wdt_init(&config);
    if (result == ESP_ERR_INVALID_STATE) {
        // Core may already have started the task watchdog.
        result = esp_task_wdt_reconfigure(&config);
    }
    watchdogCheck(result);
    if (esp_task_wdt_status(nullptr) != ESP_OK) {
        watchdogCheck(esp_task_wdt_add(nullptr)); // Arduino loop task
    }
    watchdogCheck(esp_task_wdt_reset());
}

bool initI2C() {
    if (i2cReady) return true;
    i2cReady = Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, 100000);
    if (!i2cReady) {
        setError(ERR_I2C_INIT);
        return false;
    }
    Wire.setTimeOut(50); // milliseconds; bound I2C bus transactions
    return true;
}

// Read the chip ID directly to detect a disconnected or wrong device.
bool checkBmeId(uint8_t address) {
    Wire.beginTransmission(address);
    Wire.write(uint8_t(0xD0));
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(address, uint8_t(1)) != 1) return false;
    return Wire.read() == 0x60; // BME280 (not BMP280)
}

bool initBme() {
    if (!initI2C()) {
        setError(ERR_BME_INIT);
        return false;
    }
    const uint8_t addresses[] = {0x77, 0x76}; // Adafruit default, then alternate
    for (uint8_t address : addresses) {
        if (checkBmeId(address) && bme.begin(address, &Wire)) {
            bmeAddress = address;
            bme.setSampling(Adafruit_BME280::MODE_FORCED,
                            Adafruit_BME280::SAMPLING_X1,
                            Adafruit_BME280::SAMPLING_X1,
                            Adafruit_BME280::SAMPLING_X1,
                            Adafruit_BME280::FILTER_OFF);
            Serial.printf("BME280 initialized at 0x%02X\n", address);
            return true;
        }
    }
    setError(ERR_BME_INIT);
    Serial.println("BME280 initialization failed");
    return false;
}

void updateBme() {
    if (!bmeReady) bmeReady = initBme();
    if (!bmeReady) return;

    if (!checkBmeId(bmeAddress) || !bme.takeForcedMeasurement()) {
        bmeReady = false;
        setError(ERR_BME_READ);
        return;
    }

    const float t = bme.readTemperature();
    const float h = bme.readHumidity();
    const float pa = bme.readPressure();

    if (!checkBmeId(bmeAddress) ||
        !isfinite(t) || !isfinite(h) || !isfinite(pa) ||
        t < -40.0f || t > 85.0f || h < 0.0f || h > 100.0f ||
        pa < 30000.0f || pa > 110000.0f) {
        setError(ERR_BME_READ);
        bmeReady = false;
        return; // Keep the last successful sample.
    }

    const float mmHg = pa / 133.322387415f;
    lastSample.t10 = int16_t(lroundf(t * 10.0f));
    lastSample.h10 = uint16_t(lroundf(h * 10.0f));
    lastSample.p10 = uint16_t(lroundf(mmHg * 10.0f));
    lastSample.valid = true;
    Serial.printf("BME280: %.1f C, %.1f %%RH, %.1f mmHg\n", t, h, mmHg);
}

bool wifiConnected() {
    return wifiConfigured && WiFi.status() == WL_CONNECTED &&
           WiFi.localIP() == localIP;
}

void startWiFi() {
    WiFi.mode(WIFI_STA); // Do not initialize the Ethernet controller.
    WiFi.setAutoReconnect(false); // Explicit 60-second retry in loop().
    wifiConfigured = WiFi.config(localIP, gateway, subnet, dns);
    if (!wifiConfigured) {
        setError(ERR_WIFI_CONFIG);
        Serial.println("Static IP configuration failed");
        return; // Do not accidentally use DHCP.
    }
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD); // Asynchronous association
}

void serviceWiFi(uint32_t now) {
    bool connected = wifiConnected();

    if (connected != wifiWasConnected) {
        wifiWasConnected = connected;
        if (connected) {
            Serial.print("WiFi connected: ");
            Serial.println(WiFi.localIP());
            lastUdpAttemptMs = now - UDP_RETRY_MS;
        } else {
            setError(ERR_WIFI_OFFLINE);
            udp.stop();
            udpReady = false;
            Serial.println("WiFi disconnected");
        }
    }

    if (elapsed(now, lastWiFiCheckMs, WIFI_CHECK_MS)) {
        lastWiFiCheckMs = now;
        if (!connected) {
            setError(ERR_WIFI_OFFLINE);
            Serial.println("Attempting WiFi reconnect");
            if (!wifiConfigured) startWiFi();
            else {
                // Reapply credentials/config on each attempt (also handles a
                // station that is connected but has the wrong IP).
                WiFi.disconnect(false, false);
                startWiFi();
            }
        }
    }

    if (connected && !udpReady && elapsed(now, lastUdpAttemptMs, UDP_RETRY_MS)) {
        lastUdpAttemptMs = now;
        udpReady = udp.begin(localIP, UDP_LISTEN_PORT) != 0;
        if (!udpReady) setError(ERR_UDP);
    }
}

void setLed(LedState state, uint32_t now) {
    ledState = state;
    ledStateMs = now;
    rgbLedWrite(RGB_LED_PIN,
                state == LED_RED ? LED_BRIGHTNESS : 0,
                state == LED_GREEN ? LED_BRIGHTNESS : 0, 0);
}

void serviceLed(uint32_t now) {
    if (elapsed(now, ledCycleMs, LED_PERIOD_MS)) {
        ledCycleMs = now;
        setLed(LED_GREEN, now);
        return;
    }
    switch (ledState) {
        case LED_GREEN:
            if (elapsed(now, ledStateMs, LED_PULSE_MS))
                setLed(wifiConnected() ? LED_OFF : LED_GAP, now);
            break;
        case LED_GAP:
            if (elapsed(now, ledStateMs, LED_GAP_MS))
                setLed(wifiConnected() ? LED_OFF : LED_RED, now);
            break;
        case LED_RED:
            if (elapsed(now, ledStateMs, LED_PULSE_MS))
                setLed(LED_OFF, now);
            break;
        default:
            break;
    }
}

void sendResponse(IPAddress ip, uint16_t port, const uint8_t *data, size_t length) {
    if (!udp.beginPacket(ip, port)) {
        setError(ERR_UDP);
        return;
    }
    const size_t written = udp.write(data, length);
    const int sent = udp.endPacket();
    if (written != length || !sent) setError(ERR_UDP);
}

// No asynchronous packet callback: protocol, sensor cache and state machine
// all run in the same Arduino task, so no shared-buffer locking is needed.
void serviceUdp() {
    if (!udpReady || !wifiConnected() || rebootPending) return;
    const int size = udp.parsePacket();
    if (size <= 0) return;
    ++packetCount; // Includes malformed packets and this status request.

    const IPAddress remoteIP = udp.remoteIP();
    const uint16_t remotePort = udp.remotePort();
    uint8_t request[MAX_PACKET_SIZE] = {};
    uint8_t response[MAX_PACKET_SIZE] = {};
    PACKET_ERRORS error = PERR_LENGTH;

    if (size <= int(sizeof(request)) &&
        udp.read(request, size) == size) {
        error = validateRequest(request, size);
    }
    // Drain any unread bytes (oversized or partial datagram).
    while (udp.available() > 0) {
        if (udp.read() < 0) break;
    }

    size_t bodyLength = 2;
    if (error == PERR_NONE) {
        response[0] = ACK_BYTE;
        response[1] = request[1];
        switch (request[1]) {
            case PCOMMAND_STATUS:
                put32(response + 2, uptimeSeconds());
                put32(response + 6, packetCount);
                memcpy(response + 10, SKETCH_VERSION, sizeof(SKETCH_VERSION) - 1);
                bodyLength += 8 + VERSION_STRLEN;
                break;
            case PCOMMAND_UPTIME:
                put32(response + 2, uptimeSeconds());
                bodyLength += 4;
                break;
            case PCOMMAND_READ_BME_VALS:
                if (!lastSample.valid) {
                    error = PERR_NO_SAMPLE;
                    break;
                }
                put16(response + 2, uint16_t(lastSample.t10));
                put16(response + 4, lastSample.h10);
                put16(response + 6, lastSample.p10);
                bodyLength += 6;
                break;
            case PCOMMAND_READ_LAST_ERR:
                put16(response + 2, deviceErrors);
                bodyLength += 2;
                break;
            case PCOMMAND_SET_THP_UPDATE_TIME:
                updateTimeS = get16(request + 2);
                lastBmeMs = millis(); // Start a fresh interval.
                put16(response + 2, updateTimeS);
                bodyLength += 2;
                break;
            case PCOMMAND_REBOOT:
                put16(response + 2, get16(request + 2));
                bodyLength += 2;
                rebootPending = true; // Reboot after the ACK is sent.
                rebootRequestedMs = millis();
                break;
            default:
                error = PERR_UNK_COMMAND;
                break;
        }
    }

    if (error != PERR_NONE) {
        if (error != PERR_NO_SAMPLE) setError(ERR_BAD_PACKET);
        // Match anecom.ino: NACK, error code, two reserved zero bytes.
        response[0] = NACK_BYTE;
        response[1] = error;
        response[2] = response[3] = 0;
        sendResponse(remoteIP, remotePort, response, 4);
    } else {
        put16(response + bodyLength, checksum(response, bodyLength));
        sendResponse(remoteIP, remotePort, response, bodyLength + 2);
    }
}

void setup() {
    Serial.begin(115200);
    const esp_reset_reason_t resetReason = esp_reset_reason();
    if (resetReason == ESP_RST_TASK_WDT || resetReason == ESP_RST_INT_WDT ||
        resetReason == ESP_RST_WDT) {
        setError(ERR_WATCHDOG_RESET);
    }
    initWatchdog();

    const uint32_t now = millis();
    ledCycleMs = now - LED_PERIOD_MS; // Blink immediately.
    lastWiFiCheckMs = now;
    lastUdpAttemptMs = now - UDP_RETRY_MS;
    startWiFi();

    watchdogCheck(esp_task_wdt_reset());
    updateBme(); // First reading immediately after boot, independent of WiFi.
    lastBmeMs = millis();
    Serial.printf("ESP32 BME logger %s, reset reason %d\n", SKETCH_VERSION, resetReason);
}

void loop() {
    watchdogCheck(esp_task_wdt_reset());
    uint32_t now = millis();
    serviceLed(now);

    if (rebootPending) {
        if (elapsed(now, rebootRequestedMs, REBOOT_DELAY_MS)) ESP.restart();
        delay(1);
        return;
    }

    serviceWiFi(now);
    serviceUdp();

    if (!rebootPending) {
        now = millis();
        if (elapsed(now, lastBmeMs, uint32_t(updateTimeS) * 1000UL)) {
            lastBmeMs = now;
            updateBme();
        }
    }

    delay(1); // Yield to the ESP32 networking and idle tasks.
}
