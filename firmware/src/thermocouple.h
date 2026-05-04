#pragma once
#include <Adafruit_MAX31856.h>
#include "config.h"

struct ThermocoupleReading {
    float tempC;
    bool  fault;
    uint8_t faultCode;
};

class ThermocoupleManager {
public:
    ThermocoupleManager(int8_t cs, int8_t mosi, int8_t miso, int8_t sck);

    bool begin();
    void update();

    ThermocoupleReading tc1() const { return _tc1; }
    float tempC() const { return _tc1.fault ? TEMP_FAULT_VALUE : _tc1.tempC; }
    bool anyFault() const { return _tc1.fault; }

private:
    Adafruit_MAX31856 _sensor;
    ThermocoupleReading _tc1{};
};
