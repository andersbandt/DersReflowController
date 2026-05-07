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
#include "config.h"
#include "thermocouple.h"
#include "display.h"
#include "buttons.h"
#include "reflow.h"

static Display             g_display;
static ThermocoupleManager g_tc(PIN_TC_CS, PIN_TC_MOSI, PIN_TC_MISO, PIN_TC_SCK);
static ReflowController    g_reflow(PIN_SSR1, PIN_SSR2, /*ssrFan*/ -1);
static bool                g_oledOk = false;

static const uint32_t TC_PERIOD_MS      = 1000;
static const uint32_t DISPLAY_PERIOD_MS = 250;
static const uint32_t LOG_PERIOD_MS     = 1000;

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
        case ReflowState::IDLE:    return "SW2: start";
        case ReflowState::PREHEAT:
        case ReflowState::SOAK:
        case ReflowState::RAMP_TO_PEAK:
        case ReflowState::PEAK:    return "SW2: ABORT";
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
        g_display.showReflowStatus("IDLE", 0.0f, 0.0f, 0, 0, "SW2 to start");
    } else {
        Serial.println("# OLED begin failed (continuing without display)");
    }

    Serial.println("t_s,temp_c,state,sp,duty_pct,fault");
}

void loop() {
    static uint32_t lastTcMs   = 0;
    static uint32_t lastDispMs = 0;
    static uint32_t lastLogMs  = 0;
    static float    lastTempC  = 25.0f;          // ambient guess for first display tick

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
