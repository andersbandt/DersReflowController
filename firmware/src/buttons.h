#pragma once

namespace buttons {

void begin();

// Returns true exactly once per HIGH→LOW transition on SW2 (debounced ~30 ms).
// Call every loop iteration.
bool sw2Edge();

}
