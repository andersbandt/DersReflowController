# DersReflowController — Claude Context

## What this is

Toaster oven SMD reflow controller based on ESP8266 (NodeMCU 1.0 / ESP-12E).
KiCAD schematic + PCB: `../KiCAd/Projects/DersReflowController/`
Firmware: `firmware/` (PlatformIO)

## Hardware

| Thing | Detail |
|---|---|
| MCU | NodeMCU 1.0 (ESP-12E), 5V in, onboard 3.3V reg |
| Thermocouples | 2× MAX31856 K-type (SPI) — note: **MAX31856**, not MAX31855 |
| Display | SSD1306 128×64 OLED (I2C, addr 0x3C) |
| Outputs | 4× SSR via 2N3904 drivers (top heater, bottom heater, boost, fan) |
| Buttons | 2× (SW1=start, SW2=abort) |
| LEDs | 3× red 0603 via 2N3904 |
| Buzzer | PS1240P02BT |

## GPIO map (from schematic)

| Signal | GPIO | NodeMCU pin |
|---|---|---|
| SSR1 — top heater | 16 | D0 |
| SSR2 — bottom heater | 0 | D3 |
| SSR3 — boost | 2 | D4 |
| SSR4 — fan | 14 | D5 |
| SW1 | 12 | D6 |
| SW2 | 13 | D7 |
| LED1 | 15 | D8 |
| LED2 | 3 | RX |
| LED3 | 1 | TX |
| I2C SDA (OLED) | 4 | D2 |
| I2C SCL (OLED) | 5 | D1 |
| SPI CLK (MAX31856) | 6 | left header |
| SPI MISO | 7 | left header |
| SPI MOSI | 8 | left header |
| SPI CS T1 | 11 | left header |
| SPI CS T2 | 9 | left header |
| Buzzer | 10 | left header |

Pin numbers for the left-header SPI signals (GPIO 6/7/8/9/10/11) reflect the KiCAD symbol naming; confirm against actual devkit before finalizing.

## Firmware layout

```
firmware/
├── platformio.ini        board: nodemcuv2, framework: arduino
└── src/
    ├── config.h          pin defs, profile params, WiFi creds
    ├── thermocouple.h/cpp  MAX31856 software-SPI driver
    ├── display.h/cpp     SSD1306 OLED
    ├── reflow.h/cpp      state machine + PID relay control
    ├── webui.h/cpp       ESPAsyncWebServer + WebSocket + embedded HTML
    └── main.cpp          setup/loop, buttons, LEDs, timing
```

## Key libs

- `adafruit/Adafruit MAX31856 library`
- `adafruit/Adafruit SSD1306`
- `me-no-dev/ESPAsyncWebServer`
- `bblanchon/ArduinoJson`
- `br3ttb/Arduino-PID-Library`

## Before first flash

1. Set `WIFI_SSID` / `WIFI_PASSWORD` in `src/config.h`
2. Verify left-header SPI GPIO numbers match actual devkit pinout
3. `pio run -t upload`

## Reflow profile (SAC305 default)

Preheat → 150 °C @ 1.5 °C/s → soak 90 s → ramp → 250 °C @ 2.5 °C/s → peak 10 s → cool (fan until 50 °C).
All parameters are `#define`s in `config.h`.

## Web UI

Served on port 80. Real-time scrolling temperature chart + start/abort via WebSocket at 500 ms. No file upload needed — HTML is embedded in PROGMEM.
