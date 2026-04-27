#include <Arduino.h>
#include <ESP8266WiFi.h>
#include "config.h"
#include "thermocouple.h"
#include "display.h"
#include "reflow.h"
#include "webui.h"

// ── subsystems ──────────────────────────────────────────────
ThermocoupleManager tc(PIN_TC1_CS, PIN_TC2_CS,
                       PIN_SPI_MOSI, PIN_SPI_MISO, PIN_SPI_SCK);
ReflowController    reflow(PIN_SSR1, PIN_SSR2, PIN_SSR3, PIN_SSR4);
Display             display;
WebUI               webui(reflow, tc);

// ── button state ─────────────────────────────────────────────
static uint32_t sw1LastMs    = 0;
static uint32_t sw2LastMs    = 0;
static bool     sw1Prev      = HIGH;
static bool     sw2Prev      = HIGH;
static const uint32_t DEBOUNCE_MS = 50;

static bool sw1Pressed() {
    bool cur = digitalRead(PIN_SW1);
    if (cur == LOW && sw1Prev == HIGH && millis() - sw1LastMs > DEBOUNCE_MS) {
        sw1LastMs = millis();
        sw1Prev   = LOW;
        return true;
    }
    sw1Prev = cur;
    return false;
}

static bool sw2Pressed() {
    bool cur = digitalRead(PIN_SW2);
    if (cur == LOW && sw2Prev == HIGH && millis() - sw2LastMs > DEBOUNCE_MS) {
        sw2LastMs = millis();
        sw2Prev   = LOW;
        return true;
    }
    sw2Prev = cur;
    return false;
}

// ── buzzer ───────────────────────────────────────────────────
static void beep(uint16_t durationMs = 100) {
    digitalWrite(PIN_BUZZER, HIGH);
    delay(durationMs);
    digitalWrite(PIN_BUZZER, LOW);
}

// ── LED helpers ──────────────────────────────────────────────
static void setLEDs(bool l1, bool l2, bool l3) {
    digitalWrite(PIN_LED1, l1 ? HIGH : LOW);
    // LED2/LED3 share UART RX/TX — only drive after WiFi/serial are settled
    // If you see garbage on serial, disable these two lines.
    digitalWrite(PIN_LED2, l2 ? HIGH : LOW);
    digitalWrite(PIN_LED3, l3 ? HIGH : LOW);
}

// ── WiFi ─────────────────────────────────────────────────────
static void wifiConnect() {
    display.showWifiConnecting();
    WiFi.hostname(WIFI_HOSTNAME);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

    uint8_t attempts = 0;
    while (WiFi.status() != WL_CONNECTED && attempts < 30) {
        delay(500);
        Serial.print('.');
        attempts++;
    }
    Serial.println();

    if (WiFi.status() == WL_CONNECTED) {
        Serial.printf("[WiFi] Connected: %s\n", WiFi.localIP().toString().c_str());
        display.showWifiReady(WiFi.localIP().toString().c_str());
        delay(2000);
    } else {
        Serial.println("[WiFi] Failed — running offline");
        // continue without WiFi; web UI will just be unavailable
    }
}

// ── telemetry broadcast ──────────────────────────────────────
static uint32_t lastTelemetryMs  = 0;
static uint32_t lastTcUpdateMs   = 0;
static uint32_t lastDisplayMs    = 0;

static const uint32_t TELEMETRY_INTERVAL_MS = 500;
static const uint32_t TC_UPDATE_INTERVAL_MS = 250;
static const uint32_t DISPLAY_INTERVAL_MS   = 500;

// ────────────────────────────────────────────────────────────
void setup() {
    Serial.begin(115200);
    Serial.println("\n[BOOT] DersReflowController");

    // Outputs
    pinMode(PIN_BUZZER, OUTPUT);
    digitalWrite(PIN_BUZZER, LOW);

    pinMode(PIN_LED1, OUTPUT);
    pinMode(PIN_LED2, OUTPUT);
    pinMode(PIN_LED3, OUTPUT);
    setLEDs(false, false, false);

    // Inputs
    pinMode(PIN_SW1, INPUT_PULLUP);
    pinMode(PIN_SW2, INPUT_PULLUP);

    // Display
    if (!display.begin()) {
        Serial.println("[BOOT] OLED failed — continuing without display");
    }

    // Thermocouples
    // ⚠️  Will fail until the schematic SPI pin issue is resolved.
    if (!tc.begin()) {
        Serial.println("[BOOT] ⚠ Thermocouple init failed (expected: flash-pin SPI issue)");
    }

    // Reflow controller
    reflow.begin();

    // WiFi + web UI
    wifiConnect();
    webui.begin();

    beep(50);
    delay(50);
    beep(50);

    Serial.println("[BOOT] Ready");
}

// ────────────────────────────────────────────────────────────
void loop() {
    uint32_t now = millis();

    // Periodically read thermocouples
    if (now - lastTcUpdateMs >= TC_UPDATE_INTERVAL_MS) {
        lastTcUpdateMs = now;
        tc.update();
        reflow.update(tc.avgTempC(), now);
    }

    // Handle buttons
    if (sw1Pressed()) {
        ReflowState s = reflow.state();
        if (s == ReflowState::IDLE || s == ReflowState::DONE || s == ReflowState::ERROR) {
            ReflowProfile p;
            p.preheatEndTemp    = PROFILE_PREHEAT_END_TEMP;
            p.soakTemp          = PROFILE_SOAK_TEMP;
            p.soakDurationMs    = PROFILE_SOAK_DURATION_MS;
            p.peakTemp          = PROFILE_RAMP_TO_PEAK_TEMP;
            p.peakDurationMs    = PROFILE_PEAK_DURATION_MS;
            p.coolSafeTemp      = PROFILE_COOL_SAFE_TEMP;
            p.preheatRateC_s    = PROFILE_PREHEAT_RATE_C_S;
            p.rampRateC_s       = PROFILE_RAMP_RATE_C_S;
            reflow.start(p);
            beep(100);
        }
    }

    if (sw2Pressed()) {
        if (reflow.state() != ReflowState::IDLE) {
            reflow.abort();
            beep(200);
        }
    }

    // Update LEDs based on state
    {
        ReflowState s = reflow.state();
        bool running  = (s != ReflowState::IDLE && s != ReflowState::DONE);
        bool error    = (s == ReflowState::ERROR);
        // LED1 = running, LED2 = SSR top on, LED3 = error/fault
        setLEDs(running && reflow.ssrTop(), running, error || tc.anyFault());
    }

    // Update OLED
    if (now - lastDisplayMs >= DISPLAY_INTERVAL_MS) {
        lastDisplayMs = now;
        float t1 = tc.tc1().tempC;
        float t2 = tc.tc2().tempC;
        ReflowState s = reflow.state();

        switch (s) {
            case ReflowState::IDLE:
                display.showIdle(t1, t2);
                break;
            case ReflowState::DONE:
                display.showDone();
                break;
            case ReflowState::ERROR:
                display.showError(tc.anyFault() ? "TC FAULT" : "OVER TEMP");
                break;
            default:
                display.showRunning(stateName(s),
                                    reflow.setpoint(),
                                    t1, t2,
                                    reflow.elapsedS());
                break;
        }
    }

    // Broadcast telemetry to web clients
    if (now - lastTelemetryMs >= TELEMETRY_INTERVAL_MS) {
        lastTelemetryMs = now;
        webui.pushUpdate();
    }

    // Let the ESP8266 WiFi stack breathe
    yield();
}
