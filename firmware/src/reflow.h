#pragma once
#include <Arduino.h>
#include <PID_v1.h>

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
    explicit ReflowController(int ssrTop, int ssrBot, int ssrBoost, int ssrFan);
    void begin();
    void start(const ReflowProfile& profile);
    void abort();

    // Call every loop iteration with current average temperature and delta-time.
    void update(float currentTempC, uint32_t nowMs);

    ReflowState state()     const { return _state; }
    float       setpoint()  const { return _setpoint; }
    float       pidOutput() const { return _output; }
    uint32_t    elapsedS()  const;
    bool        ssrTop()    const { return _ssrTopOn; }
    bool        ssrBot()    const { return _ssrBotOn; }
    bool        ssrFan()    const { return _ssrFanOn; }

private:
    int _pinTop, _pinBot, _pinBoost, _pinFan;

    ReflowState _state = ReflowState::IDLE;
    ReflowProfile _profile{};

    double _setpoint = 0.0;
    double _input    = 0.0;
    double _output   = 0.0;
    PID _pid;

    uint32_t _stageStartMs  = 0;
    uint32_t _runStartMs    = 0;
    uint32_t _lastPidMs     = 0;
    uint32_t _relayWindowMs = 0;

    bool _ssrTopOn   = false;
    bool _ssrBotOn   = false;
    bool _ssrFanOn   = false;

    void setState(ReflowState s, uint32_t nowMs);
    void applyRelayOutput(uint32_t nowMs);
    void allSSROff();
};
