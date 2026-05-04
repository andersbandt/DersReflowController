#include "thermocouple.h"
#include <Arduino.h>

ThermocoupleManager::ThermocoupleManager(int8_t cs, int8_t mosi, int8_t miso, int8_t sck)
    : _sensor(cs, mosi, miso, sck)
{}

bool ThermocoupleManager::begin() {
    if (!_sensor.begin()) {
        Serial.println("[TC] begin failed");
        return false;
    }
    _sensor.setThermocoupleType(MAX31856_TCTYPE_K);
    _sensor.setConversionMode(MAX31856_CONTINUOUS);
    return true;
}

void ThermocoupleManager::update() {
    _tc1.faultCode = _sensor.readFault();
    _tc1.fault = (_tc1.faultCode != 0);
    if (_tc1.fault) {
        _tc1.tempC = TEMP_FAULT_VALUE;
    } else {
        _tc1.tempC = _sensor.readThermocoupleTemperature();
    }
}
