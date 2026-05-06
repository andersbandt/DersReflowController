#include "ramp_test.h"
#include "thermocouple.h"
#include "config.h"
#include <Arduino.h>

namespace ramp {

// ---------------- tunables ----------------
static const float    HEAT_STOP_C   = 250.0f;
static const float    COOL_STOP_C   = 50.0f;
static const uint32_t MAX_HEAT_MS   = 15UL * 60 * 1000;
static const uint32_t MAX_COOL_MS   = 30UL * 60 * 1000;
static const float    STALL_C       = 1.0f;
static const uint32_t STALL_MS      = 60UL * 1000;

static const uint32_t SAMPLE_MS     = 1000;
static const uint16_t MAX_SAMPLES   = 1800;     // 30 min at 1 Hz
static const uint16_t RATE_WINDOW   = 5;
static const uint8_t  FAULT_ABORT_STREAK = 5;   // consecutive faulted reads before abort

// ---------------- state ----------------
struct Sample { float t_s; float temp_c; uint8_t phase; };
static Sample   samples[MAX_SAMPLES];
static uint16_t sampleCount = 0;

static ThermocoupleManager* g_tc = nullptr;

static Phase    g_phase        = IDLE;
static uint32_t phaseStartMs   = 0;
static uint32_t lastSampleMs   = 0;
static float    peakTemp       = 0.0f;
static bool     summaryPrinted = false;
static bool     sw2EdgePending = false;
static float    lastTempC      = 0.0f;
static float    lastRate       = 0.0f;
static uint8_t  faultStreak    = 0;

// ---------------- helpers ----------------
const char* phaseName(Phase p) {
    switch (p) {
        case IDLE:    return "IDLE";
        case HEATING: return "HEAT";
        case COOLING: return "COOL";
        case DONE:    return "DONE";
        case ABORTED: return "ABRT";
    }
    return "?";
}

const char* footerHint() {
    switch (g_phase) {
        case IDLE:    return "SW2: start";
        case HEATING: return "SW2: ABORT";
        case COOLING: return "cooling...";
        case DONE:
        case ABORTED: return "done. reset to redo";
    }
    return "";
}

static void heatersOn()  { digitalWrite(PIN_SSR1, HIGH); digitalWrite(PIN_SSR2, HIGH); }
static void heatersOff() { digitalWrite(PIN_SSR1, LOW);  digitalWrite(PIN_SSR2, LOW);  }

static void enterPhase(Phase p) {
    g_phase = p;
    phaseStartMs = millis();
}

static void recordSample(float t_s, float temp) {
    if (sampleCount >= MAX_SAMPLES) return;
    samples[sampleCount++] = { t_s, temp, (uint8_t)g_phase };
    if (temp > peakTemp) peakTemp = temp;
}

static float windowRate(uint16_t n) {
    if (sampleCount < n + 1) return 0.0f;
    const Sample& a = samples[sampleCount - 1 - n];
    const Sample& b = samples[sampleCount - 1];
    float dt = b.t_s - a.t_s;
    if (dt <= 0.0f) return 0.0f;
    return (b.temp_c - a.temp_c) / dt;
}

static int firstIndexOf(Phase p) {
    for (uint16_t i = 0; i < sampleCount; i++) if (samples[i].phase == p) return i;
    return -1;
}
static int lastIndexOf(Phase p) {
    int last = -1;
    for (uint16_t i = 0; i < sampleCount; i++) if (samples[i].phase == p) last = i;
    return last;
}

// ---------------- ASCII graph + summary ----------------
static void printAsciiGraph() {
    if (sampleCount < 2) { Serial.println("# (no graph: not enough samples)"); return; }
    const int W = 70;
    const int H = 22;
    float tmin = samples[0].temp_c, tmax = samples[0].temp_c;
    for (uint16_t i = 1; i < sampleCount; i++) {
        if (samples[i].temp_c < tmin) tmin = samples[i].temp_c;
        if (samples[i].temp_c > tmax) tmax = samples[i].temp_c;
    }
    if (tmax - tmin < 1.0f) tmax = tmin + 1.0f;

    Serial.println();
    Serial.println("# === ASCII GRAPH (temp vs time) ===");
    Serial.printf ("# Y axis: %.1fC top, %.1fC bottom\n", tmax, tmin);
    Serial.printf ("# X axis: 0s left,  %.1fs right\n",   samples[sampleCount - 1].t_s);
    Serial.println("# legend: '+'=heating  '-'=cooling  'x'=aborted");

    static char row[80];
    for (int r = 0; r < H; r++) {
        for (int c = 0; c < W; c++) row[c] = ' ';
        row[W] = '\0';
        float yTop = tmax - (tmax - tmin) *  r       / H;
        float yBot = tmax - (tmax - tmin) * (r + 1)  / H;
        for (uint16_t i = 0; i < sampleCount; i++) {
            float t = samples[i].temp_c;
            if (t > yTop || t <= yBot) continue;
            int x = (int)((float)i * (W - 1) / (sampleCount - 1));
            if (x < 0 || x >= W) continue;
            char ch = '.';
            switch ((Phase)samples[i].phase) {
                case HEATING: ch = '+'; break;
                case COOLING: ch = '-'; break;
                case ABORTED: ch = 'x'; break;
                default:      ch = '.'; break;
            }
            row[x] = ch;
        }
        if (r % 4 == 0) Serial.printf("%5.0f |%s\n", yTop, row);
        else            Serial.printf("      |%s\n", row);
    }
    Serial.print("      +");
    for (int c = 0; c < W; c++) Serial.print('-');
    Serial.println();
}

static void printSummary() {
    Serial.println();
    Serial.println("# === SUMMARY ===");
    if (sampleCount < 2) { Serial.println("# not enough data"); return; }

    int heatStart = firstIndexOf(HEATING);
    int heatEnd   = lastIndexOf(HEATING);
    int coolStart = firstIndexOf(COOLING);
    int coolEnd   = lastIndexOf(COOLING);

    if (heatStart >= 0) {
        float t0 = samples[heatStart].t_s;
        const float thresholds[] = { 50, 100, 150, 175, 200, 220 };
        Serial.println("# time to threshold (from heat start):");
        for (size_t k = 0; k < sizeof(thresholds) / sizeof(thresholds[0]); k++) {
            float th = thresholds[k];
            bool found = false;
            for (int i = heatStart; i <= heatEnd; i++) {
                if (samples[i].temp_c >= th) {
                    Serial.printf("#   %3.0fC  at t=%6.1fs  (+%6.1fs)\n",
                                  th, samples[i].t_s, samples[i].t_s - t0);
                    found = true;
                    break;
                }
            }
            if (!found) Serial.printf("#   %3.0fC  not reached\n", th);
        }
    }

    auto peakRate = [](Phase p, bool falling) -> float {
        const uint16_t W = 5;
        float best = 0.0f;
        for (uint16_t i = W; i < sampleCount; i++) {
            if (samples[i].phase != p || samples[i - W].phase != p) continue;
            float dT = samples[i].temp_c - samples[i - W].temp_c;
            float dt = samples[i].t_s    - samples[i - W].t_s;
            if (dt <= 0) continue;
            float rate = falling ? -dT / dt : dT / dt;
            if (rate > best) best = rate;
        }
        return best;
    };
    Serial.printf("# peak heat rate (5s window): %.2f C/s\n", peakRate(HEATING, false));
    Serial.printf("# peak cool rate (5s window): %.2f C/s\n", peakRate(COOLING, true));
    Serial.printf("# peak temperature: %.1f C\n", peakTemp);

    if (heatStart >= 0 && heatEnd >= 0)
        Serial.printf("# heat duration: %.1f s\n", samples[heatEnd].t_s - samples[heatStart].t_s);
    if (coolStart >= 0 && coolEnd >= 0)
        Serial.printf("# cool duration logged: %.1f s\n", samples[coolEnd].t_s - samples[coolStart].t_s);
    Serial.printf("# samples captured: %u / %u\n", sampleCount, MAX_SAMPLES);
}

// ---------------- public API ----------------
void begin(ThermocoupleManager* tc) {
    g_tc = tc;
    digitalWrite(PIN_SSR1, LOW);
    digitalWrite(PIN_SSR2, LOW);
    pinMode(PIN_SSR1, OUTPUT);
    pinMode(PIN_SSR2, OUTPUT);

    Serial.println("t_s,temp_c,phase,ssr,fault");
}

void onSw2Edge() {
    sw2EdgePending = true;
}

void update() {
    uint32_t now = millis();

    // Immediate-response abort (runs every iteration so SW2 latency is loop-time, not 1 s).
    if (sw2EdgePending && g_phase == HEATING) {
        heatersOff();
        enterPhase(COOLING);
        Serial.println("# --- aborted by SW2, COOLING ---");
        sw2EdgePending = false;
    }

    // Sample at fixed cadence. SW2 abort already handled above.
    if (now - lastSampleMs < SAMPLE_MS) return;
    lastSampleMs = now;

    g_tc->update();
    float   t_s  = now / 1000.0f;
    float   temp = g_tc->tempC();
    uint8_t flt  = g_tc->faultCode();
    lastTempC    = temp;

    if (flt != 0) {
        if (faultStreak < 255) faultStreak++;
        Serial.printf("# TC fault 0x%02X (streak %u/%u) — pulsing FAULTCLR\n",
                      flt, faultStreak, FAULT_ABORT_STREAK);
        g_tc->clearFault();
        if (faultStreak >= FAULT_ABORT_STREAK && g_phase == HEATING) {
            Serial.printf("# TC FAULT persistent (%u consecutive) — aborting heat\n",
                          faultStreak);
            heatersOff();
            enterPhase(ABORTED);
        }
    } else {
        faultStreak = 0;
    }

    switch (g_phase) {
        case IDLE:
            if (sw2EdgePending) {
                sampleCount    = 0;
                peakTemp       = temp;
                summaryPrinted = false;
                heatersOn();
                enterPhase(HEATING);
                Serial.println("# --- HEATING ---");
                sw2EdgePending = false;
            }
            break;

        case HEATING: {
            recordSample(t_s, temp);
            if (temp >= HEAT_STOP_C) {
                heatersOff();
                enterPhase(COOLING);
                Serial.printf("# --- reached %.1fC, COOLING ---\n", HEAT_STOP_C);
                break;
            }
            if (now - phaseStartMs > MAX_HEAT_MS) {
                heatersOff();
                enterPhase(COOLING);
                Serial.println("# --- max heat time exceeded, COOLING ---");
                break;
            }
            uint16_t back = STALL_MS / SAMPLE_MS;
            if (sampleCount > back) {
                float rise = samples[sampleCount - 1].temp_c -
                             samples[sampleCount - 1 - back].temp_c;
                if (rise < STALL_C) {
                    heatersOff();
                    enterPhase(ABORTED);
                    Serial.printf("# --- stall: %.2fC rise in %lus, ABORT ---\n",
                                  rise, STALL_MS / 1000);
                }
            }
            break;
        }

        case COOLING:
            recordSample(t_s, temp);
            if (temp <= COOL_STOP_C) {
                enterPhase(DONE);
                Serial.println("# --- cool, DONE ---");
            } else if (now - phaseStartMs > MAX_COOL_MS) {
                enterPhase(DONE);
                Serial.println("# --- max cool time, DONE ---");
            } else if (sampleCount >= MAX_SAMPLES) {
                enterPhase(DONE);
                Serial.println("# --- buffer full, DONE ---");
            }
            break;

        case DONE:
        case ABORTED:
            heatersOff();
            if (!summaryPrinted) {
                printAsciiGraph();
                printSummary();
                summaryPrinted = true;
                Serial.println("# (reset board to run another cycle)");
            }
            break;
    }

    if (g_phase == HEATING || g_phase == COOLING) {
        const char* ssr = (g_phase == HEATING) ? "ON" : "off";
        Serial.printf("%.1f,%.2f,%s,%s,0x%02X\n",
                      t_s, temp, phaseName(g_phase), ssr, flt);
    }

    lastRate = windowRate(RATE_WINDOW);

    // Drop any stale press the state machine didn't consume this tick.
    sw2EdgePending = false;
}

Status status() {
    uint32_t elapsed = (g_phase == IDLE) ? 0 : (millis() - phaseStartMs) / 1000;
    return Status{
        g_phase, lastTempC, lastRate, peakTemp, sampleCount, elapsed
    };
}

}  // namespace ramp
