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
        case ReflowState::ERROR:        return "ERROR";
        default:                        return "?";
    }
}

ReflowController::ReflowController(int ssrTop, int ssrBot, int ssrBoost, int ssrFan)
    : _pinTop(ssrTop), _pinBot(ssrBot), _pinBoost(ssrBoost), _pinFan(ssrFan)
    , _pid(&_input, &_output, &_setpoint, PID_KP, PID_KI, PID_KD, DIRECT)
{}

void ReflowController::begin() {
    pinMode(_pinTop,   OUTPUT);
    pinMode(_pinBot,   OUTPUT);
    pinMode(_pinBoost, OUTPUT);
    pinMode(_pinFan,   OUTPUT);
    allSSROff();

    _pid.SetOutputLimits(0, PID_RELAY_PERIOD_MS);
    _pid.SetSampleTime(PID_SAMPLE_MS);
    _pid.SetMode(MANUAL);
}

void ReflowController::start(const ReflowProfile& profile) {
    if (_state != ReflowState::IDLE && _state != ReflowState::DONE &&
        _state != ReflowState::ERROR) return;

    _profile = profile;
    _pid.SetMode(AUTOMATIC);
    setState(ReflowState::PREHEAT, millis());
    _runStartMs = millis();
    Serial.println("[REFLOW] Starting");
}

void ReflowController::abort() {
    allSSROff();
    _pid.SetMode(MANUAL);
    _state = ReflowState::IDLE;
    Serial.println("[REFLOW] Aborted");
}

void ReflowController::update(float currentTempC, uint32_t nowMs) {
    if (_state == ReflowState::IDLE || _state == ReflowState::DONE) return;

    // Safety shutoff
    if (currentTempC >= TEMP_MAX_SAFE && _state != ReflowState::ERROR) {
        Serial.printf("[REFLOW] Over-temp! %.1f°C >= %.1f°C\n",
                      currentTempC, TEMP_MAX_SAFE);
        allSSROff();
        _pid.SetMode(MANUAL);
        _state = ReflowState::ERROR;
        return;
    }

    if (currentTempC <= TEMP_FAULT_VALUE + 1.0f && _state != ReflowState::ERROR) {
        Serial.println("[REFLOW] Thermocouple fault");
        allSSROff();
        _pid.SetMode(MANUAL);
        _state = ReflowState::ERROR;
        return;
    }

    uint32_t stageElapsed = nowMs - _stageStartMs;
    _input = currentTempC;

    switch (_state) {
        case ReflowState::PREHEAT: {
            // Ramp setpoint at defined rate, cap at preheat end temp
            float elapsed_s = stageElapsed / 1000.0f;
            _setpoint = min((double)(25.0f + _profile.preheatRateC_s * elapsed_s),
                            (double)_profile.preheatEndTemp);
            if (currentTempC >= _profile.preheatEndTemp - 2.0f) {
                setState(ReflowState::SOAK, nowMs);
            }
            _ssrFanOn = false;
            break;
        }

        case ReflowState::SOAK:
            _setpoint = _profile.soakTemp;
            _ssrFanOn = false;
            if (stageElapsed >= _profile.soakDurationMs) {
                setState(ReflowState::RAMP_TO_PEAK, nowMs);
            }
            break;

        case ReflowState::RAMP_TO_PEAK: {
            float elapsed_s = stageElapsed / 1000.0f;
            _setpoint = min((double)(_profile.soakTemp + _profile.rampRateC_s * elapsed_s),
                            (double)_profile.peakTemp);
            _ssrFanOn = false;
            if (currentTempC >= _profile.peakTemp - 2.0f) {
                setState(ReflowState::PEAK, nowMs);
            }
            break;
        }

        case ReflowState::PEAK:
            _setpoint = _profile.peakTemp;
            _ssrFanOn = false;
            if (stageElapsed >= _profile.peakDurationMs) {
                setState(ReflowState::COOL, nowMs);
            }
            break;

        case ReflowState::COOL:
            _setpoint = 25.0f;
            _pid.SetMode(MANUAL);
            _output   = 0;
            allSSROff();
            _ssrFanOn = true;
            digitalWrite(_pinFan, HIGH);
            if (currentTempC <= _profile.coolSafeTemp) {
                _ssrFanOn = false;
                digitalWrite(_pinFan, LOW);
                setState(ReflowState::DONE, nowMs);
            }
            return; // skip relay output logic below

        case ReflowState::ERROR:
            allSSROff();
            return;

        default:
            return;
    }

    _pid.Compute();
    applyRelayOutput(nowMs);
}

void ReflowController::setState(ReflowState s, uint32_t nowMs) {
    _state = s;
    _stageStartMs = nowMs;
    _relayWindowMs = nowMs;
    Serial.printf("[REFLOW] → %s\n", stateName(s));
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
    _ssrTopOn = _ssrBotOn = _ssrFanOn = false;
    digitalWrite(_pinTop,   LOW);
    digitalWrite(_pinBot,   LOW);
    digitalWrite(_pinBoost, LOW);
    digitalWrite(_pinFan,   LOW);
}

uint32_t ReflowController::elapsedS() const {
    if (_state == ReflowState::IDLE) return 0;
    return (millis() - _runStartMs) / 1000;
}
