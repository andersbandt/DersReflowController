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

// Stepped-setpoint helper. Returns the next sub-SP between curSP and target.
// Step shrinks as we approach: 5 -> 3 -> 2 -> 1 C, then snap to target.
static double advanceStep(double curSP, double target) {
    double remaining = target - curSP;
    if (remaining <= 1.0) return target;
    if (remaining <= 3.0) return curSP + 1.0;
    if (remaining <= 5.0) return curSP + 2.0;
    if (remaining <= 8.0) return curSP + 3.0;
    return curSP + 5.0;
}

// PID has caught up when |actual - SP| <= this. Then the next step opens.
// Tighter -> more deliberate climb (longer ramp); looser -> faster but
// more chance of overshooting each sub-target.
static const double STEP_ADVANCE_TOL_C = 1.0;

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
    _setpoint         = 0.0;     // sentinel: first PREHEAT tick will spin up via advanceStep
    _output           = 0.0;
    _lastStepCheckMs  = 0;
    _pid.SetMode(AUTOMATIC);
    _runStartMs       = millis();
    setState(ReflowState::PREHEAT, _runStartMs);
    Serial.println("# [REFLOW] starting (stepped-SP control)");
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
            maybeAdvanceStep(currentTempC, _profile.preheatEndTemp, nowMs);
            // Exit when the sub-SP has reached the stage target AND oven has
            // caught up to it. Both conditions matter: SP-only would leave
            // PEAK transitions early; temp-only would skip the final settle.
            if (_setpoint >= (double)_profile.preheatEndTemp - 0.001 &&
                currentTempC >= _profile.preheatEndTemp - 1.0f) {
                _setpoint = _profile.soakTemp;
                setState(ReflowState::SOAK, nowMs);
            }
            break;

        case ReflowState::SOAK:
            _setpoint = _profile.soakTemp;
            if (stageElapsed >= _profile.soakDurationMs) {
                // Re-anchor sub-SP at soak temp; will step up toward peakTemp.
                _setpoint = _profile.soakTemp;
                setState(ReflowState::RAMP_TO_PEAK, nowMs);
            }
            break;

        case ReflowState::RAMP_TO_PEAK:
            maybeAdvanceStep(currentTempC, _profile.peakTemp, nowMs);
            if (_setpoint >= (double)_profile.peakTemp - 0.001 &&
                currentTempC >= _profile.peakTemp - 1.0f) {
                _setpoint = _profile.peakTemp;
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

        case ReflowState::ERROR:
            allSSROff();
            return;

        default:
            return;
    }

    if (CONTROL_FIXED_DUTY_MODE) {
        // Open-loop fixed duty: ignore PID, force ms-on per window directly.
        // Sub-setpoint still advances (above) for log/display visibility, but
        // it does not influence heater drive.
        _output = ((double)PID_RELAY_PERIOD_MS * FIXED_DUTY_PERCENT) / 100.0;
    } else {
        _pid.Compute();
    }
    applyRelayOutput(nowMs);
}

void ReflowController::maybeAdvanceStep(float currentTempC, double stageTarget,
                                       uint32_t nowMs) {
    // Throttle decisions to PID sample cadence so we don't race up the ladder
    // at loop rate (which would let SP outrun the actual oven response).
    if (nowMs - _lastStepCheckMs < (uint32_t)PID_SAMPLE_MS) return;
    _lastStepCheckMs = nowMs;

    if (_setpoint >= stageTarget) return;

    // Advance only when the oven has caught up to the current sub-SP.
    // (At cold-start the sentinel _setpoint = 0 also passes this trivially,
    // so the SP spins up at 5 C/s until it reaches actual + tol.)
    if ((double)currentTempC + STEP_ADVANCE_TOL_C < _setpoint) return;

    double prevSP = _setpoint;
    _setpoint = advanceStep(_setpoint, stageTarget);
    Serial.printf("# [REFLOW] step %.1f -> %.1f (target %.1f, T=%.1f)\n",
                  prevSP, _setpoint, stageTarget, currentTempC);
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
