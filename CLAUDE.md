# DersReflowController — Claude Context

## What this is

Toaster oven SMD reflow controller based on ESP8266 (NodeMCU 1.0 / ESP-12E).
KiCAD schematic + PCB: `../KiCAd/Projects/DersReflowController/`
Firmware: `firmware/` (PlatformIO).

Status: working closed-loop reflow controller — `firmware/src/main.cpp` is THE
controller (slow-PWM PID + state machine), web UI with a live chart is up, and
PID tuning is an ongoing run-by-run thing. (It is *not* the bring-up/ramp test
any more — that lives in `ramp_test.cpp`, kept around but unwired.)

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
| Buttons | 2× (SW1=start, SW2=abort) | **1×** — SW1 dropped, start via web UI (or SW2 from IDLE) |
| LEDs | 3× red 0603 via 2N3904 | **0** — all three removed (pads remain) |
| Buzzer | PS1240P02BT, 2N3904 driver | populated; original 2N3904 stage had bad fall edges, replaced with MOSFET + 100Ω gate. Not wired into the firmware yet — see TODO |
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
| SW2 (abort; also start from IDLE) | 13 | D7, active-LOW with internal pull-up |
| Buzzer | (`PIN_BUZZER` = 3) | currently on GPIO3 / UART RX (old LED2 pad) as a "does the piezo work at all" experiment — using it for real needs `Serial.begin(..., SERIAL_TX_ONLY)`. Intended home is GPIO10. Either way it's unused by the firmware right now |
| GPIO1 / TX, GPIO3 / RX | reserved for UART | LED2 (GPIO3) and LED3 (GPIO1) drivers removed; pins kept untouched so Serial works |

GPIO6/7/8/11 remain dedicated to the SPI flash and must NOT be used.

## Firmware layout

```
firmware/
├── platformio.ini   board: nodemcuv2, framework: arduino, flash_mode = dio,
│                    filesystem = littlefs (partition declared, currently unused),
│                    LWIP2 low-memory build
└── src/
    ├── config.h          pin defs, reflow profile params, PID gains, control-mode
    │                     switch (fixed-duty vs PID), safety limits, WiFi hostname
    ├── secrets.h         WIFI_SSID / WIFI_PASSWORD (gitignored)
    ├── secrets.h.example template for above
    ├── thermocouple.h/cpp  MAX31856 driver — hand-rolled bit-bang software-SPI
    │                       (Adafruit lib bypassed: its ctor was finicky with the
    │                       bodge-jumpered pinout). Exposes tempC()/faultCode().
    ├── display.h/cpp     SSD1306 wrapper — showReflowStatus() is the live screen;
    │                     showRampStatus() is the (unused) ramp-tool screen
    ├── reflow.h/cpp      *** THE controller *** — ReflowController: state machine
    │                     (IDLE→PREHEAT→SOAK→RAMP_TO_PEAK→PEAK→COOL→DONE / ERROR),
    │                     slow-PWM PID, two-region (bang-bang gate → capped PID) drive
    ├── webui.h/cpp       ESPAsyncWebServer + /ws WebSocket — 2 Hz telemetry push,
    │                     start/abort commands, embedded HTML/JS in PROGMEM with a
    │                     hand-rolled <canvas> temp chart (no Chart.js/uPlot dep)
    ├── buttons.h/cpp     SW2 debounce (~30 ms) + HIGH→LOW edge detect
    ├── ramp_test.h/cpp   old open-loop oven-characterization tool (heat both SSRs
    │                     to a ceiling at 100%, CSV log, ASCII graph + summary).
    │                     Still in the tree, NOT wired into main.cpp — keep for
    │                     re-baselining after hardware changes
    └── main.cpp          top-level glue: instantiates TC + reflow + webui + display;
                          non-blocking WiFi STA connect with 10 s soft timeout;
                          loop() drives 1 Hz TC reads, reflow.update() every iter,
                          250 ms display, 2 Hz web push + 1 Hz WS cleanup, 1/min
                          heap log, 1 Hz CSV log (only while a run is active)
```

`main.cpp` behaviour: SW2 in IDLE/DONE/ERROR starts the SAC305 profile from
`config.h`; SW2 while running aborts to IDLE. **Reflow control works WiFi-less** —
the web UI is a viewer-with-commands, never a watchdog; a WiFi or browser drop
must not abort a run, and the WiFi event callbacks deliberately never touch
reflow state. Serial CSV schema: `t_s,temp_c,state,sp,duty_pct,fault` (banner
and diag lines are `# `-prefixed so the stream stays CSV-clean).

To re-run the open-loop characterization instead, wire `ramp::begin/onSw2Edge/update`
(`ramp_test.h`) into `main.cpp`'s loop in place of the `g_reflow.*` calls — it's a
drop-in alternative `loop()` body that already exists.

## Key libs (exact versions in `platformio.ini`)

- `adafruit/Adafruit MAX31856 library` — **bypassed** (bit-bang SPI in `thermocouple.cpp`); kept in `lib_deps` in case it's ever reinstated
- `adafruit/Adafruit SSD1306` (+ `Adafruit GFX`, `Adafruit BusIO`) — OLED
- `me-no-dev/ESPAsyncWebServer` + `me-no-dev/ESPAsyncTCP` — web UI / WebSocket
- `bblanchon/ArduinoJson` (v7) — telemetry + command JSON
- `br3ttb/PID` (Arduino-PID-Library) — the reflow PID loop (anti-windup against output limits)

## Before first flash

1. Copy `secrets.h.example` → `secrets.h`, set `WIFI_SSID` / `WIFI_PASSWORD`
2. Confirm the boot banner reports `flash mode : 2 (DIO)` — `0` (QIO) means GPIO9/10 are still owned by flash and the firmware will misbehave
3. `pio run -t upload` (PlatformIO runs on the Windows side — see the dev-environment memory; OneDrive corrupts `.piopm`)

## Reflow profile & control

Profile (SAC305 lead-free default — all `#define`s in `config.h`):
preheat → 150 °C → soak 90 s @ 150 °C → ramp → 250 °C peak → 10 s @ peak → cool
to 50 °C (passive — fan SSR is dropped). The `*_RATE_C_S` `#define`s are advisory
only; control uses a direct stage-end-temp setpoint, not a ramped one.

Control (`config.h`):
- `CONTROL_FIXED_DUTY_MODE` — `1` = open-loop bake at `FIXED_DUTY_PERCENT` (oven characterization / current-bounded bring-up); `0` = closed-loop PID. Currently `0`.
- Closed loop: slow-PWM PID on a `PID_RELAY_PERIOD_MS` (2 s) window, both heater SSRs driven in parallel (no zone control). PID output is ms-on-per-window, hard-limited to `PID_MAX_DUTY_PERCENT` (50) so a wound-up integrator can't exceed the duty cap.
- Two-region drive: when `SP − T > PID_BB_GATE_C` (35 °C) the loop runs bang-bang at 100 % duty with the PID frozen in MANUAL; once inside the gate the PID re-engages (iTerm pre-seeded to ≈the hold duty, `PID_ITERM_SEED_PERCENT` = 12 %) and modulates down for a soft landing. `PID_KD` (60) gives real derivative braking on the approach (≈3 % duty cut per °C/s of rise) — together with the wider gate and the lower iTerm seed this is what tames the first-setpoint overshoot. These three are the obvious tuning knobs if it still over/undershoots.
- Safety: `TEMP_MAX_SAFE` (285 °C) and TC fault → ERROR, all SSRs off. Never leave the oven unattended.

## TODO / longer-term

(Web UI + live chart, the MAX31856 driver in its own module, and the `reflow` PID
+ state machine are all done. PID tuning is an ongoing, run-by-run thing, not a
tracked task. What's left:)

- **Editable reflow profile via web UI — Option B: web form + EEPROM.** Today the profile is `#define`s in `config.h` (8 numbers: preheat end-temp, soak temp, soak duration, peak temp, peak duration, cool-safe temp, preheat rate, ramp rate), so changing it means a reflash. Plan: an 8-field form in the existing web UI that POSTs a `ReflowProfile`; validate each field against a sane range (temps ≤ `TEMP_MAX_SAFE`, sane durations/rates); persist the ~32-byte blob (+ CRC/magic) via `EEPROM.h` / `EEPROM.put()` (flash-backed on ESP8266 — simpler than LittleFS for an 8-field blob, even though a littlefs partition is already declared in `platformio.ini`); load on boot, fall back to the compiled-in SAC305 defaults if the stored blob is absent or fails its check. ~an afternoon, ~50 lines. Keeps the fixed 5-stage state machine untouched. If a leaded/lead-free split is ever wanted, extend to N named EEPROM slots + a dropdown — small delta on top of this. (See the `project_webui_migration_plan` memory for the step-by-step.)
- **Bring the buzzer working properly** (wanted). Currently populated (MOSFET + 100Ω gate) but unused by the firmware, and `PIN_BUZZER` points at the GPIO3/RX experiment pad. Plan: settle the pin (GPIO10 is the intended home), restore 5V MOSFET drive, add a gate pull-down to GND so it stays off during boot/reset, tune the `tone()` frequency to the measured resonance of the PS1240P02BT, then sound it on DONE / ERROR.

## Considered and rejected

- **Automatic oven "learn"/auto-tune mode (à la Controleo3).** Controleo3 runs a ~25-min characterization bake that extracts hold-duty, time-to-rise-30 °C (inertia), and passive-cool-time, then feeds those into a feed-forward power model with a deliberately weak (±30%) PID trim. It exists because it's a *product* shipping to ovens nobody has measured. We have one oven, `ramp_test` already does the characterization, and the two-region PID is hand-tuned against that data — automating it would re-derive numbers we already have. Deemed overkill for a single-oven build. The one cheap idea worth stealing if peak overshoot ever becomes a problem: a static feed-forward hold-power term (`duty ≈ k·setpoint`, `k` read off the baseline data) added to the PID output so the integrator isn't doing all the work — one `#define`, one line, no new subsystem.
- **Reflow profile as an uploaded `.txt` command script (RAMP / HOLD / COOL DSL).** Considered as the profile-editing mechanism instead of the web form above. The parser is trivial, but a segment-list profile model forces a rewrite of the fixed 5-stage state machine, the web UI progress display (it shows stage names), and the safety clamps (peak-temp limit / max-time abort would have to scan the script) — and a malformed uploaded file is real new failure surface on a device that can drive an oven into a wall. The 4-stage shape already covers SAC305 and leaded alike, so the extra expressivity wouldn't get used. Same flavour of overkill as auto-tune for a single-oven build.
- **Second thermocouple / zone sensing.** Not wanted. (Was dropped during the B-DIO rework anyway; GPIO9 was unstable on this module even in DIO mode, so reviving it would need better decoupling or a different pin on top of the firmware work.)
