// ============================================================
// DersReflowController — top-level glue
//
// Wires up the PID reflow controller. SW2 in IDLE/DONE/ERROR starts the
// SAC305 profile (defined in config.h); SW2 while running aborts to IDLE.
// PID output is duty-capped via PID_MAX_DUTY_PERCENT — set to 50 for the
// first run after the AC-side hardware failure to bound continuous current.
//
// CSV log on serial:  t_s,temp_c,state,sp,duty_pct,fault
// ============================================================

#include <Arduino.h>
#include <ESP8266WiFi.h>
#include "config.h"
#include "thermocouple.h"
#include "display.h"
#include "buttons.h"
#include "reflow.h"
#include "webui.h"

static Display             g_display;
static ThermocoupleManager g_tc(PIN_TC_CS, PIN_TC_MOSI, PIN_TC_MISO, PIN_TC_SCK);
static ReflowController    g_reflow(PIN_SSR1, PIN_SSR2, /*ssrFan*/ -1);
static WebUI               g_web(g_reflow, g_tc);
static bool                g_oledOk = false;
static bool                g_webOk  = false;
static char                g_ipStr[20] = "";

// WiFi event handlers must outlive registration — retain at file scope.
static WiFiEventHandler    g_wifiGotIpHandler;
static WiFiEventHandler    g_wifiDisconnectedHandler;

static const uint32_t TC_PERIOD_MS        = 1000;
static const uint32_t DISPLAY_PERIOD_MS   = 250;
static const uint32_t LOG_PERIOD_MS       = 1000;
static const uint32_t WEB_PUSH_PERIOD_MS  = 500;   // 2 Hz telemetry
static const uint32_t WEB_CLEAN_PERIOD_MS = 1000;
static const uint32_t HEAP_LOG_PERIOD_MS  = 60000; // 1 min heap/frag diag
static const uint32_t WIFI_CONNECT_TIMEOUT_MS = 10000;

static ReflowProfile makeProfile() {
    ReflowProfile p;
    p.preheatEndTemp = PROFILE_PREHEAT_END_TEMP;
    p.soakTemp       = PROFILE_SOAK_TEMP;
    p.soakDurationMs = PROFILE_SOAK_DURATION_MS;
    p.peakTemp       = PROFILE_RAMP_TO_PEAK_TEMP;
    p.peakDurationMs = PROFILE_PEAK_DURATION_MS;
    p.coolSafeTemp   = PROFILE_COOL_SAFE_TEMP;
    p.preheatRateC_s = PROFILE_PREHEAT_RATE_C_S;   // advisory; stepped-SP ignores it
    p.rampRateC_s    = PROFILE_RAMP_RATE_C_S;      // advisory
    return p;
}

static const char* footerFor(ReflowState s) {
    switch (s) {
        case ReflowState::IDLE:
            // While idle, surface the IP if WiFi is up so the user knows the
            // web UI is reachable. Falls back to the SW2 prompt otherwise.
            return (g_ipStr[0] != '\0') ? g_ipStr : "SW2: start";
        case ReflowState::PREHEAT:
        case ReflowState::SOAK:
        case ReflowState::RAMP_TO_PEAK:
        case ReflowState::PEAK:    return "SW2: ABORT";
        case ReflowState::HOLD:    return "HOLD - SW2 abort";
        case ReflowState::COOL:    return "cooling...";
        case ReflowState::DONE:    return "DONE — reset";
        case ReflowState::ERROR:   return "ERROR — reset";
    }
    return "";
}

void setup() {
    Serial.begin(115200);
    delay(200);
    Serial.println();
    Serial.println("# ==========================================");
    Serial.println("# DersReflowController - PID reflow");
    Serial.printf ("# reset reason : %s\n",                 ESP.getResetReason().c_str());
    Serial.printf ("# flash mode   : %u (0=QIO, 2=DIO)\n",  ESP.getFlashChipMode());
    if (CONTROL_FIXED_DUTY_MODE) {
        Serial.printf("# control mode : FIXED DUTY @ %d%% (%d ms window)\n",
                      FIXED_DUTY_PERCENT, PID_RELAY_PERIOD_MS);
    } else {
        Serial.printf("# control mode : PID, max duty %d%% of %d ms window\n",
                      PID_MAX_DUTY_PERCENT, PID_RELAY_PERIOD_MS);
    }
    Serial.printf ("# profile peak : %.0fC, soak %.0fC for %lus\n",
                   (float)PROFILE_RAMP_TO_PEAK_TEMP,
                   (float)PROFILE_SOAK_TEMP,
                   (unsigned long)(PROFILE_SOAK_DURATION_MS / 1000));
    Serial.println("# ==========================================");
    Serial.println("# SAFETY: do NOT leave the oven unattended.");
    Serial.println("# Press SW2 to start. Press SW2 again to abort.");
    Serial.println();

    buttons::begin();
    g_oledOk = g_display.begin();
    g_tc.begin();
    g_reflow.begin();

    if (g_oledOk) {
        g_display.showReflowStatus("IDLE", 0.0f, 0.0f, 0, 0, "wifi...");
    } else {
        Serial.println("# OLED begin failed (continuing without display)");
    }

    // --- WiFi: non-blocking connect with a soft timeout. Reflow control
    // works WiFi-less; the UI just won't be reachable. We do NOT loop
    // forever here — if AP is down the bench tool still boots.
    WiFi.persistent(false);
    WiFi.mode(WIFI_STA);
    WiFi.hostname(WIFI_HOSTNAME);
    WiFi.setAutoReconnect(true);

    // Event handlers: log only. WiFi loss MUST NOT touch reflow state — the
    // controller is authoritative; the web UI is a viewer with command rights.
    g_wifiGotIpHandler = WiFi.onStationModeGotIP(
        [](const WiFiEventStationModeGotIP& e) {
            snprintf(g_ipStr, sizeof(g_ipStr), "%u.%u.%u.%u",
                     e.ip[0], e.ip[1], e.ip[2], e.ip[3]);
            Serial.printf("# wifi: got IP %s\n", g_ipStr);
        });
    g_wifiDisconnectedHandler = WiFi.onStationModeDisconnected(
        [](const WiFiEventStationModeDisconnected& e) {
            Serial.printf("# wifi: disconnected (reason=%d) — auto-reconnect armed\n",
                          (int)e.reason);
        });

    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    Serial.printf("# wifi: connecting to \"%s\"", WIFI_SSID);
    uint32_t wifiStart = millis();
    while (WiFi.status() != WL_CONNECTED &&
           millis() - wifiStart < WIFI_CONNECT_TIMEOUT_MS) {
        delay(200);
        Serial.print(".");
        ESP.wdtFeed();
    }
    Serial.println();
    if (WiFi.status() == WL_CONNECTED) {
        IPAddress ip = WiFi.localIP();
        snprintf(g_ipStr, sizeof(g_ipStr), "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
        Serial.printf("# wifi: connected, ip=%s rssi=%d\n", g_ipStr, WiFi.RSSI());
        g_web.begin();
        g_webOk = true;
    } else {
        Serial.println("# wifi: TIMEOUT — continuing headless. SW2 still works.");
    }

    Serial.printf("# heap=%u frag=%u%%\n",
                  ESP.getFreeHeap(), ESP.getHeapFragmentation());
    Serial.println("t_s,temp_c,state,sp,duty_pct,fault");
}

void loop() {
    static uint32_t lastTcMs    = 0;
    static uint32_t lastDispMs  = 0;
    static uint32_t lastLogMs   = 0;
    static uint32_t lastWebMs   = 0;
    static uint32_t lastCleanMs = 0;
    static uint32_t lastHeapMs  = 0;
    static float    lastTempC   = 25.0f;         // ambient guess for first display tick

    uint32_t now = millis();

    // --- Thermocouple read (1 Hz) ---
    if (now - lastTcMs >= TC_PERIOD_MS) {
        lastTcMs = now;
        g_tc.update();
        if (!g_tc.anyFault()) {
            lastTempC = g_tc.tempC();
        }
    }

    // --- Button handling ---
    if (buttons::sw2Edge()) {
        ReflowState st = g_reflow.state();
        if (st == ReflowState::IDLE  || st == ReflowState::DONE ||
            st == ReflowState::ERROR) {
            g_reflow.start(makeProfile());
        } else {
            g_reflow.abort();
        }
    }

    // --- PID + slow-PWM relay output every loop iteration.
    // (reflow.update() rate-limits its own PID/step work; the relay-window
    // edges run at loop rate so duty boundaries are timed accurately.)
    g_reflow.update(g_tc.tempC(), now);

    // --- Display ---
    if (g_oledOk && now - lastDispMs >= DISPLAY_PERIOD_MS) {
        lastDispMs = now;
        ReflowState st = g_reflow.state();
        g_display.showReflowStatus(stateName(st),
                                    lastTempC,
                                    g_reflow.setpoint(),
                                    g_reflow.dutyPercent(),
                                    g_reflow.elapsedS(),
                                    footerFor(st));
    }

    // --- Web telemetry push (2 Hz) + periodic WS client cleanup ---
    if (g_webOk) {
        if (now - lastWebMs >= WEB_PUSH_PERIOD_MS) {
            lastWebMs = now;
            g_web.pushUpdate();
        }
        if (now - lastCleanMs >= WEB_CLEAN_PERIOD_MS) {
            lastCleanMs = now;
            g_web.cleanup();
        }
    }

    // --- Heap / fragmentation diag (1/min, always) ---
    if (now - lastHeapMs >= HEAP_LOG_PERIOD_MS) {
        lastHeapMs = now;
        Serial.printf("# heap=%u frag=%u%% state=%s\n",
                      ESP.getFreeHeap(),
                      ESP.getHeapFragmentation(),
                      stateName(g_reflow.state()));
    }

    // --- CSV log (only while a run is active) ---
    if (now - lastLogMs >= LOG_PERIOD_MS) {
        lastLogMs = now;
        ReflowState st = g_reflow.state();
        if (st != ReflowState::IDLE && st != ReflowState::DONE) {
            Serial.printf("%.1f,%.2f,%s,%.1f,%u,0x%02X\n",
                          now / 1000.0f,
                          lastTempC,
                          stateName(st),
                          g_reflow.setpoint(),
                          g_reflow.dutyPercent(),
                          g_tc.faultCode());
        }
    }

    ESP.wdtFeed();
}
