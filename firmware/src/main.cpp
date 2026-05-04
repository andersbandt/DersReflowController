// ============================================================
// MAX31856 register-read test — bare bit-bang, no library
// ============================================================
// Software SPI, mode 1 (CPOL=0, CPHA=1) — what MAX31856 expects
// for the standard register access protocol.
//
// Reads register 0x01 (CR1, default 0x03 after we write to it,
// 0x00 on chip power-up). Then writes 0x03 (K-type, 1 sample),
// reads back, and reports.
//
// If the chip is responding, the readback after our write should
// match what we wrote. If we read back 0xFF or 0x00 always, the
// MISO path is broken or chip isn't powered/oriented correctly.
//
// Watchdog is fed every iteration to make hangs visible (we keep
// running and printing instead of resetting).
// ============================================================

#include <Arduino.h>
#include "config.h"

static const uint32_t HALF_CLK_US = 5;   // 100 kHz nominal — slow for reliability

static inline void clkLow()  { digitalWrite(PIN_TC_SCK, LOW);  delayMicroseconds(HALF_CLK_US); }
static inline void clkHigh() { digitalWrite(PIN_TC_SCK, HIGH); delayMicroseconds(HALF_CLK_US); }

// SPI mode 1: data shifted on rising edge, sampled on falling edge.
static uint8_t spiTransfer(uint8_t out) {
    uint8_t in = 0;
    for (int i = 7; i >= 0; --i) {
        clkHigh();                           // rising edge: shift
        digitalWrite(PIN_TC_MOSI, (out >> i) & 1);
        clkLow();                            // falling edge: sample
        if (digitalRead(PIN_TC_MISO)) in |= (1 << i);
    }
    return in;
}

static uint8_t readReg(uint8_t addr) {
    digitalWrite(PIN_TC_CS, LOW);
    delayMicroseconds(2);
    spiTransfer(addr & 0x7F);   // bit 7 = 0 for read
    uint8_t v = spiTransfer(0x00);
    // uint8_t v = 0;
    delayMicroseconds(2);
    digitalWrite(PIN_TC_CS, HIGH);
    delayMicroseconds(2);
    return v;
}

static void writeReg(uint8_t addr, uint8_t val) {
    digitalWrite(PIN_TC_CS, LOW);
    delayMicroseconds(2);
    spiTransfer(addr | 0x80);   // bit 7 = 1 for write
    spiTransfer(val);
    delayMicroseconds(2);
    digitalWrite(PIN_TC_CS, HIGH);
}

void setup() {
    Serial.begin(115200);
    delay(200);

    Serial.println();
    Serial.println("============================================");
    Serial.println("[BOOT] MAX31856 bit-bang register test");
    Serial.printf("  reset reason : %s\n", ESP.getResetReason().c_str());
    Serial.printf("  flash mode   : %u (0=QIO, 2=DIO)\n", ESP.getFlashChipMode());
    Serial.println("============================================");

    // Pre-set output registers BEFORE pinMode so the pins start
    // driving their idle state on the first cycle (no glitch).
    // Critical for CS — even a few µs of LOW asserts the chip and
    // starts MISO drive, which can fight flash if SDO isn't fully
    // severed.
    digitalWrite(PIN_TC_SCK,  LOW);   // CLK idles low (mode 1)
    digitalWrite(PIN_TC_MOSI, LOW);
    digitalWrite(PIN_TC_CS,   HIGH);  // CS idles high (deasserted)

    pinMode(PIN_TC_SCK,  OUTPUT);
    pinMode(PIN_TC_MOSI, OUTPUT);
    pinMode(PIN_TC_MISO, INPUT);
    pinMode(PIN_TC_CS,   OUTPUT);

    pinMode(PIN_BUZZER, OUTPUT);
    digitalWrite(PIN_BUZZER, HIGH);

    delay(100);  // let chip settle

    Serial.println("Reading registers (initial state):");
    for (uint8_t addr = 0x00; addr <= 0x0F; ++addr) {
        Serial.println("reading reg");
        uint8_t v = readReg(addr);
        Serial.printf("  reg 0x%02X = 0x%02X\n", addr, v);
        ESP.wdtFeed();
    }

    Serial.println("\nWriting CR1 = 0x03 (K-type, 1 sample avg)...");
    writeReg(0x01, 0x03);
    delay(10);
    uint8_t cr1 = readReg(0x01);
    Serial.printf("  reg 0x01 readback = 0x%02X (expect 0x03)\n", cr1);

    Serial.println("Writing CR0 = 0x80 (CMODE = 1, continuous conversion)...");
    writeReg(0x00, 0x80);
    delay(10);
    uint8_t cr0 = readReg(0x00);
    Serial.printf("  reg 0x00 readback = 0x%02X (expect 0x80)\n", cr0);

    delay(200);  // let the first conversion run (~14 Hz cadence → ~70 ms)
    Serial.println();
}

void loop() {
    static uint32_t tick = 0;
    tick++;

    uint8_t cr0    = readReg(0x00);
    uint8_t cr1    = readReg(0x01);
    uint8_t cjth   = readReg(0x0A);   // CJ temp high byte (signed °C)
    uint8_t cjtl   = readReg(0x0B);   // CJ temp low byte (fractional)
    uint8_t fault  = readReg(0x0F);

    uint8_t tcth = readReg(0x0C);
uint8_t tctm = readReg(0x0D);
uint8_t tctl = readReg(0x0E);

// Combine into 24-bit signed
int32_t tcRaw = ((int32_t)tcth << 16) |
                ((int32_t)tctm << 8)  |
                (int32_t)tctl;

// Sign extend 19-bit value
if (tcRaw & 0x800000) {  // if negative
    tcRaw |= 0xFF000000;
}

// Shift to align 19-bit value (lower 5 bits are fractional junk)
tcRaw >>= 5;

// Each LSB = 0.0078125 °C (1/128)
float tc = tcRaw * 0.0078125f;

    int16_t cjRaw = ((int8_t)cjth << 6) | (cjtl >> 2);  // 14-bit signed, 0.015625 °C/LSB
    float   cj    = cjRaw * 0.015625f;

Serial.printf("[tick %u] CR0=0x%02X CR1=0x%02X CJ=%.2f°C TC=%.2f°C fault=0x%02X\n",
              tick, cr0, cr1, cj, tc, fault);

    delay(1000);
    ESP.wdtFeed();
}
