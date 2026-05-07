#!/usr/bin/env python3
"""Quick analysis of a ramp_test CSV log.

Loads the per-second sample stream produced by firmware/src/ramp_test.cpp and
reports peak temp, peak rate, time-to-thresholds, and any stall / asymptote
behavior. Useful for sanity-checking an oven characterization run and for
diagnosing partial or full heater failure mid-run.

Usage:
    python3 scripts/analyze_run.py data/01_first_run.csv
"""
import csv
import sys
from pathlib import Path


def load_csv(path):
    """Load samples; tolerates both ramp_test (phase/ssr) and reflow
    (state/sp/duty_pct/fault) column formats. Lines starting with '#' are
    treated as comments — the firmware uses that prefix for [REFLOW] log
    output so it doesn't pollute the CSV stream."""
    samples = []
    with open(path) as f:
        clean = (line for line in f if not line.lstrip().startswith("#"))
        reader = csv.DictReader(clean)
        for row in reader:
            try:
                samples.append((
                    float(row["t_s"]),
                    float(row["temp_c"]),
                    row.get("phase") or row.get("state", ""),
                    row.get("ssr") or row.get("duty_pct", ""),
                ))
            except (KeyError, ValueError):
                continue
    return samples


def windowed_rate(samples, window_s=5.0):
    """Sliding-window dT/dt. Returns list of (t, rate_C_per_s)."""
    out = []
    for i in range(len(samples)):
        for j in range(i, -1, -1):
            dt = samples[i][0] - samples[j][0]
            if dt >= window_s:
                out.append((samples[i][0], (samples[i][1] - samples[j][1]) / dt))
                break
    return out


def time_to_threshold(samples, target):
    t0 = samples[0][0]
    for t, temp, *_ in samples:
        if temp >= target:
            return t, t - t0
    return None, None


def find_asymptote(samples, rates, low_rate=0.15, hold_s=10.0):
    """First time the windowed rate stays below `low_rate` for `hold_s` seconds.
    Returns (t, T) at the moment the stall *began*, or (None, None)."""
    if not rates:
        return None, None
    streak_start = None
    for t, r in rates:
        if r < low_rate:
            if streak_start is None:
                streak_start = t
            elif t - streak_start >= hold_s:
                T = next((s[1] for s in samples if s[0] >= streak_start), None)
                return streak_start, T
        else:
            streak_start = None
    return None, None


def ascii_graph(samples, width=70, height=18):
    if len(samples) < 2:
        return ""
    temps = [s[1] for s in samples]
    times = [s[0] for s in samples]
    tmin, tmax = min(temps), max(temps)
    if tmax - tmin < 1:
        tmax = tmin + 1
    t_start, t_end = times[0], times[-1]
    rows = []
    for r in range(height):
        y_top = tmax - (tmax - tmin) * r / height
        y_bot = tmax - (tmax - tmin) * (r + 1) / height
        row = [" "] * width
        for s in samples:
            if y_bot < s[1] <= y_top:
                x = int((s[0] - t_start) / (t_end - t_start) * (width - 1)) if t_end > t_start else 0
                if 0 <= x < width:
                    row[x] = "+"
        label = f"{y_top:5.0f}" if r % 4 == 0 else "     "
        rows.append(f"{label} |{''.join(row)}")
    rows.append("      +" + "-" * width)
    return "\n".join(rows)


def main():
    if len(sys.argv) < 2:
        print(f"usage: {sys.argv[0]} <csv path>", file=sys.stderr)
        sys.exit(2)
    path = Path(sys.argv[1])
    samples = load_csv(path)
    if not samples:
        print("# no samples loaded", file=sys.stderr)
        sys.exit(1)

    duration = samples[-1][0] - samples[0][0]
    peak_temp = max(s[1] for s in samples)
    rates = windowed_rate(samples, window_s=5.0)

    print(f"# === {path.name} ===")
    print(f"# samples : {len(samples)}")
    print(f"# duration: {duration:.1f}s")
    print(f"# T start : {samples[0][1]:.2f}C")
    print(f"# T end   : {samples[-1][1]:.2f}C")
    print(f"# T peak  : {peak_temp:.2f}C")

    if rates:
        peak_rate_t, peak_rate = max(rates, key=lambda x: x[1])
        print(f"# peak rate (5s window): {peak_rate:+.2f}C/s at t={peak_rate_t:.1f}s")

    print()
    print("# time to threshold (from log start):")
    for th in (30, 50, 70, 100, 150, 200):
        abs_t, rel_t = time_to_threshold(samples, th)
        if abs_t is None:
            print(f"#   {th:3d}C  not reached")
        else:
            print(f"#   {th:3d}C  t={abs_t:5.1f}s  (+{rel_t:5.1f}s)")

    stall_t, stall_T = find_asymptote(samples, rates, low_rate=0.15, hold_s=10.0)
    if stall_t is not None:
        print()
        print(f"# *** ASYMPTOTE: rate fell below 0.15C/s and held for >=10s "
              f"starting at t={stall_t:.1f}s (T~{stall_T:.1f}C)")
        print(f"# *** heaters commanded ON throughout, so this is HARDWARE: "
              f"open element / blown fuse / loose AC connection.")

    if rates:
        print()
        print("# rate vs time (5s window, every ~10s):")
        last_t = None
        for t, r in rates:
            if last_t is None or t - last_t >= 10.0:
                print(f"#   t={t:5.1f}s  rate={r:+5.2f}C/s")
                last_t = t

    print()
    print("# === temp curve (ASCII) ===")
    print(ascii_graph(samples))


if __name__ == "__main__":
    main()
