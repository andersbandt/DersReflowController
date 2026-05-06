# DersReflowController — Claude Context

## What this is

Toaster oven SMD reflow controller based on ESP8266 (NodeMCU 1.0 / ESP-12E).
KiCAD schematic + PCB: `../KiCAd/Projects/DersReflowController/`
Firmware: `firmware/` (PlatformIO)

## Hardware (as designed → as built, post-rework "B-DIO")

The v1 schematic put critical signals on flash-bus pins that aren't usable
without flash mode = DIO. Several peripherals were dropped during rework
to free GPIOs and keep the build sane. Always trust `firmware/src/config.h`
over the original schematic — it documents the *current* pinout.

| Thing | Original | Post-rework |
|---|---|---|
| MCU | NodeMCU 1.0 (ESP-12E), 5V in, onboard 3.3V reg | unchanged |
| Thermocouples | 2× MAX31856 K-type (SPI) | **1×** — TC2 dropped |
| Display | SSD1306 128×64 OLED (I2C, 0x3C) | unchanged, mounted upside-down → `setRotation(2)` |
| Outputs | 4× SSR via 2N3904 drivers (top, bottom, boost, fan) | **2×** populated (top + bottom). SSR3 boost dropped, SSR4 fan dropped |
| Buttons | 2× (SW1=start, SW2=abort) | **1×** — SW1 dropped, start via web UI |
| LEDs | 3× red 0603 via 2N3904 | **0** — all three removed (pads remain) |
| Buzzer | PS1240P02BT, 2N3904 driver | populated; original 2N3904 stage had bad fall edges, replaced with MOSFET + 100Ω gate |
| Flash mode | (default QIO) | **DIO** — `board_build.flash_mode = dio` in `platformio.ini` to free GPIO9/10 |

## GPIO map (current — post-rework)

Authoritative source: `firmware/src/config.h`. Reproduced here for orientation.

| Signal | GPIO | Notes |
|---|---|---|
| SSR1 — top heater | 16 | D0 |
| SSR2 — bottom heater | 0 | D3, boots HIGH (boot-strap) |
| MAX31856 SCK | 15 | D8, **bodge**: SPI_CLK rerouted from old LED1 trace |
| MAX31856 MOSI | 12 | D6, **bodge**: rerouted from old SW1 trace |
| MAX31856 MISO | 2 | D4, **bodge**: rerouted from old SSR3 trace |
| MAX31856 CS | 14 | D5, **bodge**: was on GPIO9 (unstable on this module even in DIO), then GPIO5 for bringup, now on old SSR4/fan trace. Flying jumper from CS pad → D5 |
| I2C SDA (OLED) | 4 | D2 |
| I2C SCL (OLED) | 5 | D1 |
| SW2 (abort) | 13 | D7, active-LOW with internal pull-up |
| Buzzer | 10 | (or GPIO3 if the LED2-pad experiment is still wired — `config.h:33-38`) |
| GPIO1 / TX, GPIO3 / RX | reserved for UART | LED2 (GPIO3) and LED3 (GPIO1) drivers removed; pins kept untouched so Serial works |

GPIO6/7/8/11 remain dedicated to the SPI flash and must NOT be used.

## Firmware layout

```
firmware/
├── platformio.ini        board: nodemcuv2, framework: arduino, flash_mode = dio
└── src/
    ├── config.h          pin defs, profile params, WiFi creds (via secrets.h)
    ├── secrets.h         WIFI_SSID / WIFI_PASSWORD (gitignored)
    ├── secrets.h.example template for above
    ├── thermocouple.h/cpp  STUB — real driver currently inlined in main.cpp as bit-bang SPI
    ├── display.h/cpp     SSD1306 wrapper (used by future reflow firmware; current main.cpp talks to OLED directly)
    ├── reflow.h/cpp      STUB — planned PID + state machine, not wired yet
    ├── webui.h/cpp       STUB — planned ESPAsyncWebServer + WebSocket UI, not wired yet
    └── main.cpp          *** currently the bring-up / oven-ramp characterization test, NOT the reflow controller ***
```

`main.cpp` is currently a single-purpose tool: SW2 starts a heat-to-ceiling
characterization run, logs CSV samples to serial, prints an ASCII graph and
summary stats at the end. Use this to baseline the oven before any mods.

## Key libs

- `adafruit/Adafruit MAX31856 library` (currently bypassed; bit-bang SPI in main.cpp)
- `adafruit/Adafruit SSD1306`
- `me-no-dev/ESPAsyncWebServer` (not used yet — for future web UI)
- `me-no-dev/ESPAsyncTCP`
- `bblanchon/ArduinoJson`
- `br3ttb/Arduino-PID-Library` (not used yet)

## Before first flash

1. Copy `secrets.h.example` → `secrets.h`, set `WIFI_SSID` / `WIFI_PASSWORD`
2. Confirm flash mode reports as `2` (DIO) in the boot banner — `0` (QIO) means GPIO9/10 are still owned by flash and the test will misbehave
3. `pio run -t upload`

## Reflow profile (SAC305 default — for future PID firmware)

Preheat → 150 °C @ 1.5 °C/s → soak 90 s → ramp → 250 °C @ 2.5 °C/s → peak 10 s → cool (passive — fan SSR is dropped).
All parameters are `#define`s in `config.h`.

## TODO / longer-term

- **Web UI with live graph (the original motivation for picking ESP8266).**
  ESPAsyncWebServer + WebSocket pushing temp samples at 2-4 Hz, embedded HTML/JS chart in PROGMEM. Replaces the serial CSV / ASCII-graph workflow with something usable from a phone or laptop on the same network. Roughly an afternoon of work — server bootstrap, WS lifecycle, embedded HTML/JS chart (Chart.js or uPlot), plumb in ramp-test or reflow-state data source.
- Wire up the stub `reflow.h/cpp` PID + state machine once oven characterization is done and a profile is chosen.
- Move thermocouple bit-bang code out of `main.cpp` into the `thermocouple.h/cpp` stub.
- Decide whether to bring back the buzzer properly. Current state: works but quiet (3.3V single-ended drive bypasses original 5V transistor stage). If kept: restore 5V MOSFET drive, add gate pull-down to GND so it stays off during boot/reset, and tune `tone()` frequency to the actual measured resonance.
- If second TC is ever wanted back, GPIO9 needs better decoupling or a different home — it was unstable on this module even in DIO mode.
