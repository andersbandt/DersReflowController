#include "thermocouple.h"

// SPI clock: ~100 kHz nominal. Slow on purpose — reliable across the
// flying jumpers. Tighten once routing is on a real PCB rev.
static const uint32_t HALF_CLK_US = 5;

ThermocoupleManager::ThermocoupleManager(int8_t cs, int8_t mosi, int8_t miso, int8_t sck)
    : _cs(cs), _mosi(mosi), _miso(miso), _sck(sck) {}

bool ThermocoupleManager::begin() {
    // Set idle states BEFORE pinMode so the pins start driving the right
    // level on cycle 1 — CS in particular must idle HIGH or the chip
    // asserts and starts driving MISO immediately.
    digitalWrite(_sck,  LOW);     // CLK idles low (mode 1)
    digitalWrite(_mosi, LOW);
    digitalWrite(_cs,   HIGH);    // CS idles high (deasserted)
    pinMode(_sck,  OUTPUT);
    pinMode(_mosi, OUTPUT);
    pinMode(_miso, INPUT);
    pinMode(_cs,   OUTPUT);

    delay(50);
    writeReg(0x01, 0x03);         // CR1: K-type, 1-sample averaging
    delay(10);
    writeReg(0x00, 0x80);         // CR0: continuous conversion
    delay(200);                   // first conversion ~70 ms at 14 Hz
    return true;
}

// SPI mode 1: shift on rising edge, sample on falling edge.
uint8_t ThermocoupleManager::spiTransfer(uint8_t out) {
    uint8_t in = 0;
    for (int i = 7; i >= 0; --i) {
        digitalWrite(_sck, HIGH); delayMicroseconds(HALF_CLK_US);
        digitalWrite(_mosi, (out >> i) & 1);
        digitalWrite(_sck, LOW);  delayMicroseconds(HALF_CLK_US);
        if (digitalRead(_miso)) in |= (1 << i);
    }
    return in;
}

uint8_t ThermocoupleManager::readReg(uint8_t addr) {
    digitalWrite(_cs, LOW);  delayMicroseconds(2);
    spiTransfer(addr & 0x7F);     // bit 7 = 0 for read
    uint8_t v = spiTransfer(0x00);
    delayMicroseconds(2);
    digitalWrite(_cs, HIGH); delayMicroseconds(2);
    return v;
}

void ThermocoupleManager::writeReg(uint8_t addr, uint8_t val) {
    digitalWrite(_cs, LOW);  delayMicroseconds(2);
    spiTransfer(addr | 0x80);     // bit 7 = 1 for write
    spiTransfer(val);
    delayMicroseconds(2);
    digitalWrite(_cs, HIGH);
}

void ThermocoupleManager::clearFault() {
    // CR0: CMODE=1 (continuous, preserved), FAULTCLR=1 (self-clearing pulse).
    writeReg(0x00, 0x82);
}

void ThermocoupleManager::update() {
    _tc1.faultCode = readReg(0x0F);
    _tc1.fault     = (_tc1.faultCode != 0);

    uint8_t tcth = readReg(0x0C);
    uint8_t tctm = readReg(0x0D);
    uint8_t tctl = readReg(0x0E);

    int32_t r = ((int32_t)tcth << 16) | ((int32_t)tctm << 8) | (int32_t)tctl;
    if (r & 0x800000) r |= 0xFF000000;   // sign-extend 24-bit
    r >>= 5;                              // align 19-bit value
    _tc1.tempC = r * 0.0078125f;          // 1/128 °C/LSB
}
