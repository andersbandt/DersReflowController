#pragma once
#include <Arduino.h>
#include "config.h"

// Bit-bang software-SPI driver for MAX31856.
//
// We don't use Adafruit_MAX31856 here because the post-rework board routes
// SPI onto bodge-jumpered GPIOs (see config.h) and the Adafruit lib's
// constructor was finicky with that pinout. Direct register I/O over a
// hand-rolled mode-1 bit-bang is small, predictable, and matches what the
// original bring-up firmware proved out.

struct ThermocoupleReading {
    float    tempC;
    bool     fault;
    uint8_t  faultCode;
};

class ThermocoupleManager {
public:
    ThermocoupleManager(int8_t cs, int8_t mosi, int8_t miso, int8_t sck);

    bool begin();
    void update();

    // Pulse CR0.FAULTCLR (self-clearing) to clear latched fault status bits.
    // In comparator mode (the default set by begin()) SR auto-clears anyway,
    // but this is the documented recovery path for a sticky/transient fault.
    void clearFault();

    ThermocoupleReading tc1()       const { return _tc1; }
    float               tempC()     const { return _tc1.fault ? TEMP_FAULT_VALUE : _tc1.tempC; }
    uint8_t             faultCode() const { return _tc1.faultCode; }
    bool                anyFault()  const { return _tc1.fault; }

private:
    int8_t              _cs, _mosi, _miso, _sck;
    ThermocoupleReading _tc1{};

    uint8_t spiTransfer(uint8_t out);
    uint8_t readReg(uint8_t addr);
    void    writeReg(uint8_t addr, uint8_t val);
};
