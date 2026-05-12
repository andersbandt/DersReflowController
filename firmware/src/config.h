#pragma once
#include <Arduino.h>
#include "secrets.h"   // WIFI_SSID / WIFI_PASSWORD (gitignored)

// ============================================================
// PIN DEFINITIONS — DersReflowController, post-rework "B-DIO"
// ============================================================
// Hardware reworked from v1 schematic to free GPIOs from the
// flash bus. Flash is configured for DIO mode (see platformio.ini)
// so GPIO9 and GPIO10 are usable as general GPIO. GPIO6/7/8/11
// remain dedicated to flash and MUST NOT be used.
//
// Drops vs schematic v1:
//   - SSR3 (boost heater) removed → GPIO2 freed
//   - TC2 (second MAX31856) removed → GPIO9 freed
//   - LED2 + driver removed → GPIO3 freed
//   - SW1 (start button) removed → GPIO12 freed
// ============================================================

// Software SPI to MAX31856s (keep-TC2 plan)
// Names use PIN_TC_* prefix to avoid colliding with the ESP8266
// Arduino core's PIN_SPI_* macros (those name the HSPI pins, 14/13/12).
#define PIN_TC_SCK      15   // bodge: SPI_CLK net rerouted onto LED1 pin (GPIO15)
#define PIN_TC_MOSI     12   // bodge: SPI_MOSI net rerouted onto SW1 pin  (GPIO12)
#define PIN_TC_MISO     2    // bodge: SPI_MISO net rerouted onto SSR3 pin (GPIO2)
#define PIN_TC_CS       14   // GPIO14 (D5) — was SSR4/fan pin; fan dropped to free
                             // I2C SCL (GPIO5). Requires a flying jumper from
                             // MAX31856 CS pad → D5 pin on dev board.
// TC1 dropped — its CS would have been on GPIO3 (LED2/UART RX). Leaving GPIO3
// untouched preserves serial RX. The SPI_CS_T1 net is unbodged and dead-ends
// at the unpopulated TC1 footprint.

// Buzzer — TEMP: moved off GPIO10 onto GPIO3 (LED2 pad) to test whether the
// piezo/driver works at all. GPIO3 is UART RX; sacrificing it requires
// Serial.begin(..., SERIAL_TX_ONLY) so the UART peripheral releases the pin.
// Run a flying jumper from the LED2 driver input (or buzzer input directly)
// to GPIO3 / D9 on the devkit. Restore to GPIO10 once buzzer is verified.
#define PIN_BUZZER      3

// I2C — SSD1306 OLED
#define PIN_I2C_SDA     4
#define PIN_I2C_SCL     5

// SSR outputs (active HIGH → 2N3904 → relay coil)
#define PIN_SSR1        16   // top heater
#define PIN_SSR2        0    // bottom heater (boot strap, must boot HIGH)
// SSR4 (fan) dropped — GPIO14 reassigned to PIN_TC_CS

// Buttons (active LOW, internal pull-up)
#define PIN_SW2         13   // abort (start button removed; start via web UI)

// (LED1 removed in rework — its GPIO15 trace now carries SPI_CLK)

// ============================================================
// Bring-up gates — set to 1 BEFORE the PCB rework is done so
// we don't crash on un-reworked hardware. Flip to 0 only after
// you've cut/spliced per the bodge guide.
// ============================================================
#define BRINGUP_SKIP_TC      1
#define BRINGUP_SKIP_BUZZER  1

// OLED I2C address (SA0 tied to GND → 0x3C)
#define OLED_ADDR       0x3C
#define OLED_WIDTH      128
#define OLED_HEIGHT     64

// ============================================================
// WiFi — SSID/password live in secrets.h (gitignored)
// ============================================================
#define WIFI_HOSTNAME  "reflow"

// ============================================================
// Reflow profile — SAC305 lead-free default
// ============================================================
#define PROFILE_PREHEAT_END_TEMP    150.0f
#define PROFILE_SOAK_TEMP           150.0f
#define PROFILE_SOAK_DURATION_MS    90000UL
#define PROFILE_RAMP_TO_PEAK_TEMP   250.0f   // SAC305 peak
#define PROFILE_PEAK_DURATION_MS    10000UL
#define PROFILE_COOL_SAFE_TEMP      50.0f
#define PROFILE_PREHEAT_RATE_C_S    1.5f
#define PROFILE_RAMP_RATE_C_S       2.5f

// Safety
#define TEMP_MAX_SAFE               285.0f
#define TEMP_FAULT_VALUE           -273.0f

// ============================================================
// PID
// ============================================================
#define PID_KP              20.0   // sized so error~50C saturates the duty cap
#define PID_KI              0.05
#define PID_KD              60.0   // derivative braking on the approach. With a
                                   // 1 s sample dInput ~= rate-of-rise (C/s), so
                                   // the D-term sheds ~Kd ms-on per C/s of climb
                                   // (60 ms-on = 3% duty per C/s) -> at ~1.5-3 C/s
                                   // near the first setpoint that's a 5-15% duty
                                   // cut going in. This is the lever against the
                                   // overshoot-to-~170C. (Old 3.0 was a no-op:
                                   // ~4 ms-on at climb speed.)
#define PID_RELAY_PERIOD_MS 2000
#define PID_SAMPLE_MS       1000

// Cap on PID output, in percent of PID_RELAY_PERIOD_MS. Only used when
// CONTROL_FIXED_DUTY_MODE = 0 (closed-loop PID). Bounds continuous current
// draw even if the integrator winds up.
#define PID_MAX_DUTY_PERCENT 50

// iTerm preload (percent of window) applied when the PID re-engages at the edge
// of the bang-bang gate. SetMode(AUTOMATIC) snapshots *_output into the PID's
// integral term, so reflow.cpp sets _output to this first; otherwise it would
// snapshot the 100% bang-bang value and the loop would stay clamped at the duty
// cap straight through the overshoot. Sized near the oven's hold duty at the
// first setpoint so the loop arrives roughly balanced instead of still pushing
// 25%+ as it crosses the target.
#define PID_ITERM_SEED_PERCENT 12

// Bang-bang gate: when (SP - T) exceeds this, force 100% duty and freeze
// the PID. Inside the gate the PID re-engages (iTerm preloaded to
// PID_ITERM_SEED_PERCENT) and modulates down for a soft landing. A wider gate
// gives the PID more runway to taper and lets the D-term braking bite before
// the setpoint; 35 C trades a little climb time for much less overshoot.
#define PID_BB_GATE_C        35.0

// Control mode:
//   1 = FIXED DUTY  — open-loop bake; heaters run at FIXED_DUTY_PERCENT in
//                     every active state. PID is dormant. Use this to
//                     characterize the oven's open-loop response, baseline
//                     the equilibrium temp at a given duty, and verify the
//                     hardware before trusting the closed loop.
//   0 = PID         — closed-loop on temperature, output capped by
//                     PID_MAX_DUTY_PERCENT.
// Fixed duty is the right starting point post-hardware-failure: it bounds
// current draw, gives a clean dataset of open-loop response, and reveals
// the steady-state temp the oven can hit without any control complexity.
#define CONTROL_FIXED_DUTY_MODE  0
#define FIXED_DUTY_PERCENT       50    // Only used when CONTROL_FIXED_DUTY_MODE=1.
                                       // 50 = the characterized safe baseline.
