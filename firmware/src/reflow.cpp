#include "reflow.h"
#include "config.h"
#include <Arduino.h>

const char* stateName(ReflowState s) {
    switch (s) {
        case ReflowState::IDLE:         return "IDLE";
        case ReflowState::PREHEAT:      return "PREHEAT";
        case ReflowState::SOAK:         return "SOAK";
        case ReflowState::RAMP_TO_PEAK: return "RAMP";
        case ReflowState::PEAK:         return "PEAK";
        case ReflowState::COOL:         return "COOL";
        case ReflowState::DONE:         return "DONE";
        case ReflowState::HOLD:         return "HOLD";
        case ReflowState::ERROR:        return "ERROR";
        default:                        return "?";
    }
}

ReflowController::ReflowController(int ssrTop, int ssrBot, int ssrFan)
    : _pinTop(ssrTop), _pinBot(ssrBot), _pinFan(ssrFan)
    , _pid(&_input, &_output, &_setpoint, PID_KP, PID_KI, PID_KD, DIRECT)
{}

void ReflowController::begin() {
    digitalWrite(_pinTop, LOW);
    digitalWrite(_pinBot, LOW);
    pinMode(_pinTop, OUTPUT);
    pinMode(_pinBot, OUTPUT);
    // Fan pin intentionally not configured: post-rework hardware drops the
    // fan SSR. Constructor still takes the arg for API stability.

    // Output range = ms-on per slow-PWM window. Cap at PID_MAX_DUTY_PERCENT
    // so the PID can never demand more than the configured max duty cycle,
    // even when the integrator winds up on a cold start. The PID library
    // does its own anti-windup against the output limits.
    const long maxOnMs =
        ((long)PID_RELAY_PERIOD_MS * PID_MAX_DUTY_PERCENT) / 100;
    _pid.SetOutputLimits(0, maxOnMs);
    _pid.SetSampleTime(PID_SAMPLE_MS);
    _pid.SetMode(MANUAL);
    if (CONTROL_FIXED_DUTY_MODE) {
        Serial.printf("# [REFLOW] FIXED DUTY mode @ %d%% (%d ms on / %d ms off per window)\n",
                      FIXED_DUTY_PERCENT,
                      (PID_RELAY_PERIOD_MS * FIXED_DUTY_PERCENT) / 100,
                      PID_RELAY_PERIOD_MS - (PID_RELAY_PERIOD_MS * FIXED_DUTY_PERCENT) / 100);
    } else {
        Serial.printf("# [REFLOW] PID limits 0..%ld ms-on / %d ms window (%d%% max duty)\n",
                      maxOnMs, PID_RELAY_PERIOD_MS, PID_MAX_DUTY_PERCENT);
    }
}

void ReflowController::start(const ReflowProfile& profile) {
    if (_state != ReflowState::IDLE && _state != ReflowState::DONE &&
        _state != ReflowState::ERROR) return;

    _profile          = profile;
    _setpoint         = profile.preheatEndTemp;
    _output           = 0.0;
    _pid.SetMode(AUTOMATIC);
    _runStartMs       = millis();
    setState(ReflowState::PREHEAT, _runStartMs);
    Serial.println("# [REFLOW] starting (direct-SP PID)");
}

void ReflowController::hold(float setpointC) {
    if (_state != ReflowState::IDLE && _state != ReflowState::DONE &&
        _state != ReflowState::ERROR) return;

    _setpoint   = setpointC;
    _output     = 0.0;
    _pid.SetMode(AUTOMATIC);
    _runStartMs = millis();
    setState(ReflowState::HOLD, _runStartMs);
    Serial.printf("# [REFLOW] holding @ %.1fC\n", setpointC);
}

void ReflowController::abort() {
    allSSROff();
    _pid.SetMode(MANUAL);
    _output = 0.0;
    _state  = ReflowState::IDLE;
    Serial.println("# [REFLOW] aborted");
}

void ReflowController::update(float currentTempC, uint32_t nowMs) {
    if (_state == ReflowState::IDLE || _state == ReflowState::DONE) return;

    // --- Safety gates (run before any heater drive) ---
    if (currentTempC >= TEMP_MAX_SAFE && _state != ReflowState::ERROR) {
        Serial.printf("# [REFLOW] over-temp! %.1fC >= %.1fC\n",
                      currentTempC, TEMP_MAX_SAFE);
        allSSROff();
        _pid.SetMode(MANUAL);
        _state = ReflowState::ERROR;
        return;
    }
    if (currentTempC <= TEMP_FAULT_VALUE + 1.0f && _state != ReflowState::ERROR) {
        Serial.println("# [REFLOW] thermocouple fault");
        allSSROff();
        _pid.SetMode(MANUAL);
        _state = ReflowState::ERROR;
        return;
    }

    _input = currentTempC;
    uint32_t stageElapsed = nowMs - _stageStartMs;

    switch (_state) {
        case ReflowState::PREHEAT:
            _setpoint = _profile.preheatEndTemp;
            if (currentTempC >= _profile.preheatEndTemp - 1.0f) {
                _setpoint = _profile.soakTemp;
                setState(ReflowState::SOAK, nowMs);
            }
            break;

        case ReflowState::SOAK:
            _setpoint = _profile.soakTemp;
            if (stageElapsed >= _profile.soakDurationMs) {
                _setpoint = _profile.peakTemp;
                setState(ReflowState::RAMP_TO_PEAK, nowMs);
            }
            break;

        case ReflowState::RAMP_TO_PEAK:
            _setpoint = _profile.peakTemp;
            if (currentTempC >= _profile.peakTemp - 1.0f) {
                setState(ReflowState::PEAK, nowMs);
            }
            break;

        case ReflowState::PEAK:
            _setpoint = _profile.peakTemp;
            if (stageElapsed >= _profile.peakDurationMs) {
                setState(ReflowState::COOL, nowMs);
            }
            break;

        case ReflowState::COOL:
            // Heaters off, passive cool only (no fan in current hardware).
            _setpoint = _profile.coolSafeTemp;
            _pid.SetMode(MANUAL);
            _output  = 0.0;
            allSSROff();
            if (currentTempC <= _profile.coolSafeTemp) {
                setState(ReflowState::DONE, nowMs);
            }
            return;       // skip PID compute / relay output below

        case ReflowState::HOLD:
            // _setpoint was fixed by hold(); never self-transitions. Falls
            // through to the same two-region drive as the climbing stages.
            break;

        case ReflowState::ERROR:
            allSSROff();
            return;

        default:
            return;
    }

    if (CONTROL_FIXED_DUTY_MODE) {
        // Open-loop fixed duty: ignore PID, force ms-on per window directly.
        _output = ((double)PID_RELAY_PERIOD_MS * FIXED_DUTY_PERCENT) / 100.0;
    } else {
        // Two-region control: bang-bang full-on outside the gate, PID inside.
        double err = _setpoint - currentTempC;
        if (err > PID_BB_GATE_C) {
            _output = (double)PID_RELAY_PERIOD_MS;          // 100% duty
            if (_pid.GetMode() != MANUAL) _pid.SetMode(MANUAL);
        } else {
            if (_pid.GetMode() == MANUAL) {
                // Preload iTerm to ~the hold duty (PID_ITERM_SEED_PERCENT)
                // before re-engaging PID. SetMode(AUTOMATIC) snapshots
                // *_output into iTerm; without this it would snapshot the
                // 100% bang-bang value and the loop would stay clamped at the
                // duty cap straight through the overshoot.
                _output = (double)PID_RELAY_PERIOD_MS * PID_ITERM_SEED_PERCENT / 100.0;
                _pid.SetMode(AUTOMATIC);
            }
            _pid.Compute();
        }
    }
    applyRelayOutput(nowMs);
}

void ReflowController::setState(ReflowState s, uint32_t nowMs) {
    _state         = s;
    _stageStartMs  = nowMs;
    _relayWindowMs = nowMs;
    Serial.printf("# [REFLOW] -> %s\n", stateName(s));
}

void ReflowController::applyRelayOutput(uint32_t nowMs) {
    uint32_t windowPos = nowMs - _relayWindowMs;
    if (windowPos >= (uint32_t)PID_RELAY_PERIOD_MS) {
        _relayWindowMs = nowMs;
        windowPos = 0;
    }
    bool on = (windowPos < (uint32_t)_output);
    _ssrTopOn = on;
    _ssrBotOn = on;
    digitalWrite(_pinTop, on ? HIGH : LOW);
    digitalWrite(_pinBot, on ? HIGH : LOW);
}

void ReflowController::allSSROff() {
    _ssrTopOn = false;
    _ssrBotOn = false;
    digitalWrite(_pinTop, LOW);
    digitalWrite(_pinBot, LOW);
}

uint32_t ReflowController::elapsedS() const {
    if (_state == ReflowState::IDLE) return 0;
    return (millis() - _runStartMs) / 1000;
}

uint8_t ReflowController::dutyPercent() const {
    if (PID_RELAY_PERIOD_MS == 0) return 0;
    double pct = (_output * 100.0) / (double)PID_RELAY_PERIOD_MS;
    if (pct < 0)   pct = 0;
    if (pct > 100) pct = 100;
    return (uint8_t)pct;
}
