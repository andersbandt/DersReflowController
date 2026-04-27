#include "thermocouple.h"
#include "config.h"
#include <Arduino.h>

ThermocoupleManager::ThermocoupleManager(int8_t cs1, int8_t cs2,
                                         int8_t mosi, int8_t miso, int8_t sck)
    : _sensor1(cs1, mosi, miso, sck)
    , _sensor2(cs2, mosi, miso, sck)
{}

bool ThermocoupleManager::begin() {
    bool ok = true;

    if (!_sensor1.begin()) {
        Serial.println("[TC] Sensor 1 begin failed");
        ok = false;
    } else {
        _sensor1.setThermocoupleType(MAX31856_TCTYPE_K);
        _sensor1.setConversionMode(MAX31856_CONTINUOUS);
    }

    if (!_sensor2.begin()) {
        Serial.println("[TC] Sensor 2 begin failed");
        ok = false;
    } else {
        _sensor2.setThermocoupleType(MAX31856_TCTYPE_K);
        _sensor2.setConversionMode(MAX31856_CONTINUOUS);
    }

    return ok;
}

void ThermocoupleManager::update() {
    _tc1 = readSensor(_sensor1);
    _tc2 = readSensor(_sensor2);
}

ThermocoupleReading ThermocoupleManager::readSensor(Adafruit_MAX31856 &sensor) {
    ThermocoupleReading r;
    r.faultCode = sensor.readFault();
    r.fault = (r.faultCode != 0);
    if (r.fault) {
        r.tempC = TEMP_FAULT_VALUE;
    } else {
        r.tempC = sensor.readThermocoupleTemperature();
    }
    return r;
}

float ThermocoupleManager::avgTempC() const {
    if (_tc1.fault && _tc2.fault) return TEMP_FAULT_VALUE;
    if (_tc1.fault) return _tc2.tempC;
    if (_tc2.fault) return _tc1.tempC;
    return (_tc1.tempC + _tc2.tempC) * 0.5f;
}
