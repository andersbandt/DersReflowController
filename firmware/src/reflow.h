#pragma once
#include <Arduino.h>
#include <PID_v1.h>

// Reflow controller — slow-PWM PID on AC zero-crossing SSRs.
//
// CONTROL STRATEGY: stepped setpoint ("moving target").
// In the climbing phases (PREHEAT, RAMP_TO_PEAK) the PID setpoint isn't
// jumped straight to the stage end-temp. Instead it advances in sub-steps
// (5 -> 3 -> 2 -> 1 C, smaller as the stage target approaches) every time
// the actual oven temp catches the current sub-setpoint within a tolerance.
// This biases the PID for an aggressive climb when far from target and a
// soft, low-overshoot landing near it. Step advance and PID compute both
// run at PID_SAMPLE_MS cadence; output edges run at loop rate.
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

    double _setpoint = 0.0;        // current sub-setpoint (advances in steps)
    double _input    = 0.0;
    double _output   = 0.0;        // PID output: 0..PID_RELAY_PERIOD_MS = ms-on per window
    PID    _pid;

    uint32_t _stageStartMs    = 0;
    uint32_t _runStartMs      = 0;
    uint32_t _relayWindowMs   = 0;
    uint32_t _lastStepCheckMs = 0;

    bool _ssrTopOn = false;
    bool _ssrBotOn = false;

    void setState(ReflowState s, uint32_t nowMs);
    void applyRelayOutput(uint32_t nowMs);
    void allSSROff();
    void maybeAdvanceStep(float currentTempC, double stageTarget, uint32_t nowMs);
};
