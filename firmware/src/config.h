#pragma once
#include <Arduino.h>

// ============================================================
// PIN DEFINITIONS — from schematic DersReflowController v1
// ============================================================
//
// ⚠️  SCHEMATIC BUG: SPI signals and BUZZER are routed to
//     GPIO6–11 (CLK/SCLK, SDO/MISO, SD1/MOSI, CMD/CS,
//     SD2, SD3 on the NodeMCU left header).  These pins are
//     hardwired to the ESP8266's internal QSPI flash and
//     CANNOT be used as GPIO — touching them crashes the MCU.
//
//     Schematic revision needed:
//       SPI_CLK  → e.g. some free GPIO after re-routing SSRs
//       SPI_MOSI → …
//       SPI_MISO → …
//       SPI_CS_T1/T2 → …
//       BUZZER  → …
//
//     Until the board is revised the defines below match the
//     schematic pin numbers so they are easy to update.
// ============================================================

// SPI — MAX31856 thermocouple ICs (software SPI)
// ❌  GPIO6-11 are flash memory pins — schematic needs revision
#define PIN_SPI_SCK     6   // CLK(SCLK) — flash pin
#define PIN_SPI_MOSI    8   // SD1(MOSI) — flash pin
#define PIN_SPI_MISO    7   // SDO(MISO) — flash pin
#define PIN_TC1_CS      11  // CMD(CS)   — flash pin
#define PIN_TC2_CS      9   // SD2       — flash pin

// Buzzer — ❌ GPIO10 is a flash pin
#define PIN_BUZZER      10  // SD3 — flash pin

// I2C — SSD1306 OLED
#define PIN_I2C_SDA     4   // D2 / GPIO4  ✓
#define PIN_I2C_SCL     5   // D1 / GPIO5  ✓

// SSR outputs (active HIGH → 2N3904 → relay coil)
// ⚠️  GPIO0 and GPIO2 are boot-strapped HIGH; the 2N3904
//     pull-up on the relay coil keeps them high at boot,
//     so SSR should be OFF (relay open) at reset.
#define PIN_SSR1        16  // D0 / GPIO16 — top heater    ✓
#define PIN_SSR2        0   // D3 / GPIO0  — bottom heater ⚠ boot pin
#define PIN_SSR3        2   // D4 / GPIO2  — boost heater  ⚠ boot pin
#define PIN_SSR4        14  // D5 / GPIO14 — fan           ✓

// Buttons (active LOW, internal pull-up enabled)
#define PIN_SW1         12  // D6 / GPIO12 ✓
#define PIN_SW2         13  // D7 / GPIO13 ✓

// LEDs (active HIGH → 2N3904)
// ⚠️  GPIO15 must be LOW at boot (has external pull-down in schematic)
// ⚠️  GPIO1/GPIO3 are UART TX/RX — LED2/3 will glitch during serial use
#define PIN_LED1        15  // D8 / GPIO15 ⚠ boot constraint
#define PIN_LED2        3   // RX / GPIO3  ⚠ UART RX
#define PIN_LED3        1   // TX / GPIO1  ⚠ UART TX

// OLED I2C address (SA0 tied to GND → 0x3C)
#define OLED_ADDR       0x3C
#define OLED_WIDTH      128
#define OLED_HEIGHT     64

// ============================================================
// WiFi — edit before flashing
// ============================================================
#define WIFI_SSID      "your-ssid"
#define WIFI_PASSWORD  "your-password"
#define WIFI_HOSTNAME  "reflow"

// ============================================================
// Reflow profile — SAC305 lead-free default
// ============================================================
#define PROFILE_PREHEAT_END_TEMP    150.0f  // °C
#define PROFILE_SOAK_TEMP           150.0f  // °C
#define PROFILE_SOAK_DURATION_MS    90000UL // 90 s
#define PROFILE_RAMP_TO_PEAK_TEMP   250.0f  // °C
#define PROFILE_PEAK_DURATION_MS    10000UL // 10 s
#define PROFILE_COOL_SAFE_TEMP      50.0f   // °C — fan off point
#define PROFILE_PREHEAT_RATE_C_S    1.5f    // °C/s — preheat ramp
#define PROFILE_RAMP_RATE_C_S       2.5f    // °C/s — ramp to peak

// Safety
#define TEMP_MAX_SAFE               300.0f  // °C — emergency shutoff
#define TEMP_FAULT_VALUE           -273.0f  // sentinel: thermocouple fault

// ============================================================
// PID
// ============================================================
#define PID_KP              4.0
#define PID_KI              0.05
#define PID_KD              3.0
#define PID_RELAY_PERIOD_MS 2000   // relay switching window (ms)
#define PID_SAMPLE_MS       1000   // PID compute interval (ms)
