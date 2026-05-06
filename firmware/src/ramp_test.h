#pragma once
#include <stdint.h>

class ThermocoupleManager;

// Oven ramp/cool characterization. Heats both SSRs at 100% duty to a
// safe ceiling, logs CSV samples to serial, then lets the oven cool
// passively while continuing to log. At the end (DONE/ABORTED) prints
// an ASCII graph and a summary block.
//
// Operator flow: SW2 in IDLE → start; SW2 in HEATING → abort to COOL.
// Bail-outs: TC fault, temp ceiling, max-time, stall-detect.

namespace ramp {

enum Phase : uint8_t { IDLE = 0, HEATING, COOLING, DONE, ABORTED };

struct Status {
    Phase    phase;
    float    tempC;
    float    rateC_s;       // sliding 5-sample window
    float    peakC;
    uint16_t sampleCount;
    uint32_t elapsedSec;    // since current phase started
};

// Wire in dependencies. The TC pointer must outlive ramp::*.
void begin(ThermocoupleManager* tc);

// Call every loop iteration. Internally rate-limits sampling to 1 Hz,
// but handles SW2-driven aborts immediately.
void update();

// Notify of a debounced SW2 press edge. Latched until the state
// machine consumes it (or it ages out at the next sample tick).
void onSw2Edge();

// For UI / logging.
Status      status();
const char* phaseName(Phase p);
const char* footerHint();

}
