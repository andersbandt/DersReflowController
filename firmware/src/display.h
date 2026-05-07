#pragma once
#include <Adafruit_SSD1306.h>

class Display {
public:
    Display();
    bool begin();

    // Reflow-controller screens (used by the future PID firmware).
    void showIdle(float tc);
    void showRunning(const char* stage, float setpoint,
                     float tc, uint32_t elapsedS);
    void showDone();
    void showError(const char* msg);
    void showWifiConnecting();
    void showWifiReady(const char* ip);

    // Bring-up / oven characterization screen.
    // phaseStr is a short label ("IDLE", "HEAT", "COOL", "DONE", "ABRT").
    // footerHint shows the current SW2 prompt or status.
    void showRampStatus(const char* phaseStr,
                        float    tempC,
                        float    rateC_s,
                        float    peakC,
                        uint16_t sampleCount,
                        uint32_t elapsedSec,
                        const char* footerHint);

    // Reflow control screen — state, current temp, sub-setpoint, slow-PWM duty,
    // and stage-elapsed. footerHint is a short prompt ("SW2 to start", etc.).
    void showReflowStatus(const char* stateStr,
                          float    tempC,
                          float    setpointC,
                          uint8_t  dutyPct,
                          uint32_t elapsedSec,
                          const char* footerHint);

private:
    Adafruit_SSD1306 _oled;
    void header(const char* label);
    void footer(float tc);
};
