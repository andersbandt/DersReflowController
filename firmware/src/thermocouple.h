#pragma once
#include <Adafruit_MAX31856.h>

struct ThermocoupleReading {
    float tempC;
    bool  fault;
    uint8_t faultCode;
};

class ThermocoupleManager {
public:
    ThermocoupleManager(int8_t cs1, int8_t cs2,
                        int8_t mosi, int8_t miso, int8_t sck);

    bool begin();
    void update();

    ThermocoupleReading tc1() const { return _tc1; }
    ThermocoupleReading tc2() const { return _tc2; }
    float avgTempC() const;
    bool anyFault() const { return _tc1.fault || _tc2.fault; }

private:
    Adafruit_MAX31856 _sensor1;
    Adafruit_MAX31856 _sensor2;
    ThermocoupleReading _tc1{};
    ThermocoupleReading _tc2{};

    ThermocoupleReading readSensor(Adafruit_MAX31856 &sensor);
};
