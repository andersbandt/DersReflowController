#include "display.h"
#include "config.h"
#include <Wire.h>

Display::Display()
    : _oled(OLED_WIDTH, OLED_HEIGHT, &Wire, -1)
{}

bool Display::begin() {
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
    Wire.setClock(400000);   // 400 kHz so full-screen redraws don't dominate the loop
    if (!_oled.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
        Serial.println("[OLED] begin failed");
        return false;
    }
    _oled.setRotation(2);    // panel mounted upside-down on this build
    _oled.clearDisplay();
    _oled.setTextColor(SSD1306_WHITE);
    _oled.display();
    return true;
}

void Display::header(const char* label) {
    _oled.clearDisplay();
    _oled.setTextSize(1);
    _oled.setCursor(0, 0);
    _oled.print(label);
    _oled.drawLine(0, 9, OLED_WIDTH - 1, 9, SSD1306_WHITE);
}

void Display::footer(float tc) {
    _oled.setTextSize(1);
    char buf[22];
    snprintf(buf, sizeof(buf), "T:%.1f C", tc);
    _oled.setCursor(0, OLED_HEIGHT - 8);
    _oled.print(buf);
    _oled.display();
}

void Display::showIdle(float tc) {
    header("  REFLOW CTRL");
    _oled.setTextSize(1);
    _oled.setCursor(0, 16);
    _oled.println("  Ready");
    _oled.setCursor(0, 28);
    _oled.println("  Start: web UI");
    footer(tc);
}

void Display::showRunning(const char* stage, float setpoint,
                           float tc, uint32_t elapsedS) {
    header(stage);
    _oled.setTextSize(2);
    char buf[16];
    snprintf(buf, sizeof(buf), "%.0f", tc);
    _oled.setCursor(0, 14);
    _oled.print(buf);
    _oled.setTextSize(1);
    _oled.print((char)247); // degree symbol
    _oled.print("C");

    _oled.setTextSize(1);
    _oled.setCursor(70, 14);
    snprintf(buf, sizeof(buf), "Sp:%.0f", setpoint);
    _oled.print(buf);

    uint32_t m = elapsedS / 60;
    uint32_t s = elapsedS % 60;
    snprintf(buf, sizeof(buf), "%02lu:%02lu", (unsigned long)m, (unsigned long)s);
    _oled.setCursor(70, 24);
    _oled.print(buf);

    footer(tc);
}

void Display::showDone() {
    header(" REFLOW DONE");
    _oled.setTextSize(1);
    _oled.setCursor(20, 24);
    _oled.println("Cooling down...");
    _oled.setCursor(10, 36);
    _oled.println("SW1: new cycle");
    _oled.display();
}

void Display::showError(const char* msg) {
    header("!!! ERROR !!!");
    _oled.setTextSize(1);
    _oled.setCursor(0, 18);
    _oled.println(msg);
    _oled.setCursor(0, 40);
    _oled.println("SW1: reset");
    _oled.display();
}

void Display::showWifiConnecting() {
    header("  WIFI");
    _oled.setCursor(0, 20);
    _oled.setTextSize(1);
    _oled.println("  Connecting...");
    _oled.display();
}

void Display::showWifiReady(const char* ip) {
    header("  WIFI OK");
    _oled.setCursor(0, 20);
    _oled.setTextSize(1);
    _oled.println("  http://");
    _oled.setCursor(0, 30);
    _oled.println(ip);
    _oled.display();
}

void Display::showReflowStatus(const char* stateStr,
                                float    tempC,
                                float    setpointC,
                                uint8_t  dutyPct,
                                uint32_t elapsedSec,
                                const char* footerHint) {
    char buf[24];

    _oled.clearDisplay();
    _oled.setTextColor(SSD1306_WHITE);

    _oled.setTextSize(1);
    _oled.setCursor(0, 0);
    snprintf(buf, sizeof(buf), "Reflow  %s", stateStr);
    _oled.print(buf);
    _oled.drawLine(0, 9, OLED_WIDTH - 1, 9, SSD1306_WHITE);

    _oled.setTextSize(2);
    _oled.setCursor(0, 14);
    snprintf(buf, sizeof(buf), "%.1f", tempC);
    _oled.print(buf);
    _oled.setTextSize(1);
    _oled.print((char)247); _oled.print("C");

    _oled.setTextSize(1);
    _oled.setCursor(0, 36);
    snprintf(buf, sizeof(buf), "SP=%.1f duty=%u%%", setpointC, dutyPct);
    _oled.print(buf);

    _oled.setCursor(0, 46);
    uint32_t m = elapsedSec / 60;
    uint32_t s = elapsedSec % 60;
    snprintf(buf, sizeof(buf), "stage %02lu:%02lu",
             (unsigned long)m, (unsigned long)s);
    _oled.print(buf);

    _oled.setCursor(0, OLED_HEIGHT - 8);
    _oled.print(footerHint);
    _oled.display();
}

void Display::showRampStatus(const char* phaseStr,
                              float    tempC,
                              float    rateC_s,
                              float    peakC,
                              uint16_t sampleCount,
                              uint32_t elapsedSec,
                              const char* footerHint) {
    char buf[24];

    _oled.clearDisplay();
    _oled.setTextColor(SSD1306_WHITE);

    _oled.setTextSize(1);
    _oled.setCursor(0, 0);
    snprintf(buf, sizeof(buf), "Ramp test  %s", phaseStr);
    _oled.print(buf);
    _oled.drawLine(0, 9, OLED_WIDTH - 1, 9, SSD1306_WHITE);

    _oled.setTextSize(2);
    _oled.setCursor(0, 14);
    snprintf(buf, sizeof(buf), "%.1f", tempC);
    _oled.print(buf);
    _oled.setTextSize(1);
    _oled.print((char)247); _oled.print("C");

    _oled.setCursor(0, 36);
    snprintf(buf, sizeof(buf), "t=%lus  %.2fC/s",
             (unsigned long)elapsedSec, rateC_s);
    _oled.print(buf);

    _oled.setCursor(0, 46);
    snprintf(buf, sizeof(buf), "peak=%.1f n=%u", peakC, sampleCount);
    _oled.print(buf);

    _oled.setCursor(0, OLED_HEIGHT - 8);
    _oled.print(footerHint);
    _oled.display();
}
