#include "buttons.h"
#include <Arduino.h>
#include "config.h"

namespace buttons {

void begin() {
    pinMode(PIN_SW2, INPUT_PULLUP);
}

bool sw2Edge() {
    static bool     prev = false;
    static uint32_t lastChangeMs = 0;
    bool now = (digitalRead(PIN_SW2) == LOW);
    uint32_t ms = millis();
    if (now != prev && (ms - lastChangeMs) > 30) {
        lastChangeMs = ms;
        prev = now;
        return now;     // press edge only (release ignored)
    }
    return false;
}

}
