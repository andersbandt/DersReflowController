#pragma once
#include <Arduino.h>
#include <PID_v1.h>

// Reflow controller — slow-PWM PID on AC zero-crossing SSRs.
//
// CONTROL STRATEGY: direct stage-target setpoint, two-region drive.
// In each climbing stage the PID setpoint is the stage end-temp from the
// first tick. When (SP - T) exceeds PID_BB_GATE_C the loop is bang-bang
// at 100% duty (PID frozen in MANUAL). Once temp is within the gate, PID
// re-engages (iTerm pre-seeded to half the duty cap) and modulates down
// to a soft landing. PID_MAX_DUTY_PERCENT only bounds the in-gate region;
// bang-bang ignores it.
//
// SLOW PWM: PID output is in milliseconds-on-per-window with a window of
// PID_RELAY_PERIOD_MS (default 2000 ms). Both heater SSRs are driven in
// parallel — no zone control. Zero-crossing SSRs handle their own ON/OFF
// alignment so software jitter at sub-cycle granularity doesn't matter.

enum class ReflowState : uint8_t {
    IDLE,
    PREHEAT,
    SOAK,
    RAMP_TO_PEAK,
    PEAK,
    COOL,
    DONE,
    HOLD,        // park at a web-entered setpoint indefinitely (no profile, no DONE)
    ERROR,
};

const char* stateName(ReflowState s);

struct ReflowProfile {
    float preheatEndTemp;    // °C
    float soakTemp;          // °C
    uint32_t soakDurationMs; // ms
    float peakTemp;          // °C
    uint32_t peakDurationMs; // ms
    float coolSafeTemp;      // °C
    float preheatRateC_s;
    float rampRateC_s;
};

class ReflowController {
public:
    explicit ReflowController(int ssrTop, int ssrBot, int ssrFan);
    void begin();
    void start(const ReflowProfile& profile);
    void hold(float setpointC);   // closed-loop park at setpointC until abort()
    void abort();

    // Call every loop iteration with current average temperature and delta-time.
    void update(float currentTempC, uint32_t nowMs);

    ReflowState state()       const { return _state; }
    float       setpoint()    const { return (float)_setpoint; }
    float       pidOutput()   const { return (float)_output; }
    uint8_t     dutyPercent() const;            // 0..100, derived from PID output
    uint32_t    elapsedS()    const;
    bool        ssrTop()      const { return _ssrTopOn; }
    bool        ssrBot()      const { return _ssrBotOn; }
    bool        ssrFan()      const { return false; }   // fan SSR dropped post-rework

private:
    int _pinTop, _pinBot, _pinFan;

    ReflowState   _state = ReflowState::IDLE;
    ReflowProfile _profile{};

    double _setpoint = 0.0;        // current stage target (°C)
    double _input    = 0.0;
    double _output   = 0.0;        // PID output: 0..PID_RELAY_PERIOD_MS = ms-on per window
    PID    _pid;

    uint32_t _stageStartMs    = 0;
    uint32_t _runStartMs      = 0;
    uint32_t _relayWindowMs   = 0;

    bool _ssrTopOn = false;
    bool _ssrBotOn = false;

    void setState(ReflowState s, uint32_t nowMs);
    void applyRelayOutput(uint32_t nowMs);
    void allSSROff();
};
