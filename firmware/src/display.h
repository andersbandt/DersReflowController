#pragma once
#include <Adafruit_SSD1306.h>

enum class ReflowState : uint8_t;  // forward decl from reflow.h

class Display {
public:
    Display();
    bool begin();
    void showIdle(float tc1, float tc2);
    void showRunning(const char* stage, float setpoint,
                     float tc1, float tc2, uint32_t elapsedS);
    void showDone();
    void showError(const char* msg);
    void showWifiConnecting();
    void showWifiReady(const char* ip);

private:
    Adafruit_SSD1306 _oled;
    void header(const char* label);
    void footer(float tc1, float tc2);
};
