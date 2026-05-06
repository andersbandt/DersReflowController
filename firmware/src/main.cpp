// ============================================================
// DersReflowController — top-level glue
//
// Right now this just wires together the bring-up / oven-ramp
// characterization test. Once baseline curves are captured, the
// PID reflow controller (reflow.h/cpp) will replace ramp_test
// behind the same buttons + display + thermocouple modules.
// ============================================================

#include <Arduino.h>
#include "config.h"
#include "thermocouple.h"
#include "display.h"
#include "buttons.h"
#include "ramp_test.h"

static Display             g_display;
static ThermocoupleManager g_tc(PIN_TC_CS, PIN_TC_MOSI, PIN_TC_MISO, PIN_TC_SCK);
static bool                g_oledOk = false;

static const uint32_t DISPLAY_PERIOD_MS = 250;   // throttle full-screen redraws

void setup() {
    Serial.begin(115200);
    delay(200);
    Serial.println();
    Serial.println("# ==========================================");
    Serial.println("# DersReflowController - oven ramp test");
    Serial.printf ("# reset reason: %s\n",            ESP.getResetReason().c_str());
    Serial.printf ("# flash mode  : %u (0=QIO, 2=DIO)\n", ESP.getFlashChipMode());
    Serial.println("# ==========================================");
    Serial.println("# SAFETY: do NOT leave the oven unattended.");
    Serial.println("# Press SW2 to start. Press SW2 again to abort.");
    Serial.println();

    buttons::begin();
    g_oledOk = g_display.begin();
    g_tc.begin();
    ramp::begin(&g_tc);

    if (g_oledOk) {
        g_display.showRampStatus("IDLE", 0.0f, 0.0f, 0.0f, 0, 0, "SW2 to start");
    } else {
        Serial.println("# OLED begin failed (continuing without display)");
    }
}

void loop() {
    if (buttons::sw2Edge()) ramp::onSw2Edge();
    ramp::update();

    static uint32_t lastDisplayMs = 0;
    if (g_oledOk && millis() - lastDisplayMs >= DISPLAY_PERIOD_MS) {
        lastDisplayMs = millis();
        ramp::Status s = ramp::status();
        g_display.showRampStatus(ramp::phaseName(s.phase),
                                 s.tempC, s.rateC_s, s.peakC,
                                 s.sampleCount, s.elapsedSec,
                                 ramp::footerHint());
    }

    ESP.wdtFeed();
}
