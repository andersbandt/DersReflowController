#!/usr/bin/env python3
"""Quick analysis of a ramp_test or reflow CSV log.

Loads the per-second sample stream produced by firmware/src/ramp_test.cpp or
the reflow logger (serial UART or browser-side "Save CSV" download), reports
peak temp, peak rate, time-to-thresholds, and any stall / asymptote behavior.
Optionally renders a matplotlib plot with temperature + setpoint trace, a
duty-cycle subplot, and state-region shading.

Usage:
    python3 scripts/analyze_run.py data/run.csv                       # text + plot
    python3 scripts/analyze_run.py data/run.csv --save run.png        # also save PNG
    python3 scripts/analyze_run.py data/run.csv --save run.png --no-show
                                                                       # headless render
    python3 scripts/analyze_run.py data/run.csv --ascii               # text + ASCII chart
"""
import argparse
import csv
import sys
from pathlib import Path
from typing import NamedTuple, Optional


class Sample(NamedTuple):
    """One row of the CSV. Indexed access (s[0], s[1]) preserves the prior
    tuple shape used by windowed_rate / ascii_graph; keyword fields (s.sp,
    s.duty) are used by the new plotter."""
    t: float
    temp: float
    state: str
    duty: Optional[int]
    sp: Optional[float]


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
                t    = float(row["t_s"])
                temp = float(row["temp_c"])
            except (KeyError, ValueError):
                continue
            state = (row.get("phase") or row.get("state") or "").strip()

            duty_raw = (row.get("duty_pct") or row.get("ssr") or "").strip()
            if duty_raw.upper() == "ON":
                duty = 100
            elif duty_raw.upper() == "OFF":
                duty = 0
            else:
                try:    duty = int(float(duty_raw))
                except ValueError: duty = None

            sp_raw = (row.get("sp") or "").strip()
            try:    sp = float(sp_raw) if sp_raw else None
            except ValueError: sp = None

            samples.append(Sample(t, temp, state, duty, sp))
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


def find_asymptote(samples, rates, low_rate=0.15, hold_s=10.0,
                   min_duty=35, min_sp_gap=5.0):
    """Hardware-stall detector: rate stays low while duty is HIGH and temp
    is well below SP. That combination is "heaters commanded on but nothing
    happening" — open element, blown fuse, AC connection.
    Filters out normal plateaus (SOAK/PEAK with low duty by design)."""
    if not rates:
        return None, None
    # Index samples by time so we can look up duty/sp at each rate point.
    by_t = sorted(samples, key=lambda s: s.t)
    def _sample_near(t):
        for s in by_t:
            if s.t >= t:
                return s
        return None
    streak_start = None
    for t, r in rates:
        if r >= low_rate:
            streak_start = None
            continue
        s = _sample_near(t)
        if s is None:
            continue
        duty_ok   = s.duty is not None and s.duty >= min_duty
        sp_gap_ok = s.sp is not None and s.temp < s.sp - min_sp_gap
        if duty_ok and sp_gap_ok:
            if streak_start is None:
                streak_start = t
            elif t - streak_start >= hold_s:
                T = next((sm.temp for sm in by_t if sm.t >= streak_start), None)
                return streak_start, T
        else:
            streak_start = None
    return None, None


# ---------------------------------------------------------------------------
# Per-stage grading (PID-specific)
# ---------------------------------------------------------------------------

def per_stage_stats(samples):
    """Walk the sample stream and produce a list of stage summaries in
    chronological order. Each entry captures the bounds, temp range,
    duty stats, and tracking-error stats (vs the stage SP)."""
    stages = []
    cur = None
    for s in samples:
        if cur is None or s.state != cur['state']:
            if cur is not None:
                stages.append(cur)
            cur = {
                'state':  s.state,
                't0':     s.t,    't1':     s.t,
                'T0':     s.temp, 'T1':     s.temp,
                'T_max':  s.temp, 'T_min':  s.temp,
                'sp_last': s.sp,
                'duty_max': s.duty if s.duty is not None else 0,
                'duty_sum': 0, 'duty_n': 0,
                'track_max': None,   # max (T - SP) — overshoot
                'track_min': None,   # min (T - SP) — undershoot
                'samples_n': 0,
            }
        cur['t1']      = s.t
        cur['T1']      = s.temp
        cur['T_max']   = max(cur['T_max'], s.temp)
        cur['T_min']   = min(cur['T_min'], s.temp)
        cur['sp_last'] = s.sp
        cur['samples_n'] += 1
        if s.duty is not None:
            cur['duty_max']  = max(cur['duty_max'], s.duty)
            cur['duty_sum'] += s.duty
            cur['duty_n']   += 1
        if s.sp is not None:
            err = s.temp - s.sp
            cur['track_max'] = err if cur['track_max'] is None else max(cur['track_max'], err)
            cur['track_min'] = err if cur['track_min'] is None else min(cur['track_min'], err)
    if cur is not None:
        stages.append(cur)
    return stages


def print_stage_table(stages, cap_duty):
    """Compact one-row-per-stage report. Climb stages get a duty-utilization
    flag; flat-SP stages get a tracking-error flag."""
    print()
    print("# === per-stage summary ===")
    hdr = ("stage", "t0", "dur", "T_in", "T_out", "T_max",
           "rate", "duty_avg", "duty_max", "OS", "US")
    print("# {:<6} {:>6} {:>6} {:>6} {:>6} {:>6} {:>6} {:>8} {:>8} {:>6} {:>6}".format(*hdr))
    for s in stages:
        dur = s['t1'] - s['t0']
        rate = (s['T1'] - s['T0']) / dur if dur > 0 else 0.0
        duty_avg = s['duty_sum'] / s['duty_n'] if s['duty_n'] else 0.0
        # Overshoot (above SP) / undershoot (below SP); only meaningful for
        # flat-SP stages but harmless to print for all.
        os_str = f"{s['track_max']:+5.1f}" if s['track_max'] is not None else "    --"
        us_str = f"{s['track_min']:+5.1f}" if s['track_min'] is not None else "    --"
        print("# {:<6} {:>6.1f} {:>6.1f} {:>6.1f} {:>6.1f} {:>6.1f} {:>+6.2f} "
              "{:>8.1f} {:>8d} {:>6} {:>6}".format(
                  s['state'], s['t0'], dur, s['T0'], s['T1'], s['T_max'],
                  rate, duty_avg, int(s['duty_max']), os_str, us_str))
    print(f"# (cap = {cap_duty}% duty; OS = max temp − SP; US = min temp − SP)")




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


# Reflow + ramp-test state names → translucent fill colors. Anything not in
# this map gets no shading (e.g. IDLE/DONE/ERROR rows shouldn't appear in the
# CSV anyway, but be defensive).
_STATE_COLORS = {
    "PREHEAT":      "#3a5fcd",  # blue
    "SOAK":         "#cdcd00",  # yellow
    "RAMP_TO_PEAK": "#cd853f",  # tan/orange
    "PEAK":         "#cd0000",  # red
    "COOL":         "#808080",  # gray
    "HEAT":         "#cd853f",  # ramp_test heat phase
    "ABRT":         "#cd0000",
}


# SAC305 reference profile — matches firmware config.h PROFILE_* defaults.
# Plotted as an overlay so the actual oven trace can be visually graded
# against the spec ramp rates (the firmware's own SP trace is just the
# stage target, so it draws as a step — useful but not a profile).
SAC305_PREHEAT_END_C  = 150.0
SAC305_SOAK_S         = 90.0
SAC305_PEAK_C         = 250.0
SAC305_PEAK_S         = 10.0
SAC305_PREHEAT_RATE   = 1.5   # °C/s
SAC305_RAMP_RATE      = 2.5   # °C/s

# Passive-cool reference. Typical observed downslope is roughly -2..-4 °C/s;
# -3 is drawn as a straight-line reference through the COOL region so the run's
# actual cooldown is easy to eyeball against it. Stops at the cool-safe temp
# (matches firmware PROFILE_COOL_SAFE_TEMP).
COOL_REF_RATE         = -3.0  # °C/s
COOL_REF_TARGET_C     = 50.0  # °C — don't extend the reference below this


def reference_profile(t0, T0):
    """Build the SAC305 reference (t, T) trace anchored at (t0, T0).
    Returns parallel time + temp lists covering preheat → soak → ramp → peak.
    No cool segment — passive cool isn't part of the spec."""
    ts, Ts = [t0], [T0]
    # Preheat ramp; clamp dT so a warm-oven restart doesn't draw backwards.
    dT = max(0.0, SAC305_PREHEAT_END_C - T0)
    t = t0 + dT / SAC305_PREHEAT_RATE
    ts.append(t); Ts.append(SAC305_PREHEAT_END_C)
    # Soak (flat)
    t += SAC305_SOAK_S
    ts.append(t); Ts.append(SAC305_PREHEAT_END_C)
    # Ramp to peak
    t += (SAC305_PEAK_C - SAC305_PREHEAT_END_C) / SAC305_RAMP_RATE
    ts.append(t); Ts.append(SAC305_PEAK_C)
    # Peak (flat)
    t += SAC305_PEAK_S
    ts.append(t); Ts.append(SAC305_PEAK_C)
    return ts, Ts


def _state_runs(samples):
    """Yield (state, t_start, t_end) spans where the state is constant."""
    if not samples:
        return
    cur_state = samples[0].state
    cur_start = samples[0].t
    for s in samples[1:]:
        if s.state != cur_state:
            yield cur_state, cur_start, s.t
            cur_state = s.state
            cur_start = s.t
    yield cur_state, cur_start, samples[-1].t


def plot_run(samples, csv_path, save_path=None, show=True):
    """Render temp + setpoint + duty with state-shaded background regions.
    Returns True if a plot was produced, False if matplotlib was unavailable
    (so the caller can fall back to ASCII)."""
    try:
        import matplotlib.pyplot as plt
        import matplotlib.patches as mpatches
    except ImportError:
        print("# matplotlib not installed — falling back to ASCII.",
              file=sys.stderr)
        print("# install with:  pip install matplotlib", file=sys.stderr)
        return False

    if not samples:
        print("# no samples to plot", file=sys.stderr)
        return False

    times  = [s.t    for s in samples]
    temps  = [s.temp for s in samples]
    has_sp   = any(s.sp   is not None for s in samples)
    has_duty = any(s.duty is not None for s in samples)

    if has_duty:
        fig, (ax_t, ax_d) = plt.subplots(
            2, 1, sharex=True, figsize=(11, 6.5),
            gridspec_kw={"height_ratios": [3, 1]})
        axes = (ax_t, ax_d)
    else:
        fig, ax_t = plt.subplots(1, 1, figsize=(11, 5))
        ax_d = None
        axes = (ax_t,)

    # State-region shading (drawn first so traces sit on top).
    used_states = []
    for state, t0, t1 in _state_runs(samples):
        color = _STATE_COLORS.get(state)
        if not color:
            continue
        for ax in axes:
            ax.axvspan(t0, t1, color=color, alpha=0.18, lw=0)
        if state not in used_states:
            used_states.append(state)

    # Temp trace + setpoint.
    ax_t.plot(times, temps, color="#d2691e", lw=1.6, label="temp_c")
    if has_sp:
        sp_t = [s.t  for s in samples if s.sp is not None]
        sp_v = [s.sp for s in samples if s.sp is not None]
        if sp_t:
            ax_t.plot(sp_t, sp_v, color="#222", lw=1.0, ls="--",
                      label="setpoint")

    # SAC305 reference profile (sloped ramps at spec rates). Anchored at the
    # run's first sample so the comparison is fair regardless of starting T.
    ref_t, ref_T = reference_profile(times[0], temps[0])
    ax_t.plot(ref_t, ref_T, color="#0a7", lw=1.3, ls=":",
              label="SAC305 spec")

    # Cool-rate reference line: a straight -3 °C/s slope anchored at the start
    # of the COOL region (the captured trace's downslope often looks vertical
    # at run-length time scales, so this gives it something to read against).
    cool_run = next(((t0, t1) for st, t0, t1 in _state_runs(samples)
                     if st == "COOL"), None)
    if cool_run is not None:
        ct0, _ = cool_run
        cT0 = next((s.temp for s in samples if s.t >= ct0), temps[0])
        # Run until the reference would hit the cool-safe temp, but never draw
        # past the end of the captured data.
        t_to_safe = ct0 + max(0.0, cT0 - COOL_REF_TARGET_C) / abs(COOL_REF_RATE)
        ct_end = min(t_to_safe, times[-1])
        ax_t.plot([ct0, ct_end],
                  [cT0, cT0 + COOL_REF_RATE * (ct_end - ct0)],
                  color="#1565c0", lw=1.3, ls="-.", label="cool ref")

    ax_t.set_ylabel("Temperature (°C)")
    ax_t.grid(True, alpha=0.3)
    ax_t.set_title(Path(csv_path).name)

    # Build a legend that mixes the line traces with state-color patches.
    handles = []
    handles.append(plt.Line2D([0], [0], color="#d2691e", lw=1.6, label="temp"))
    if has_sp:
        handles.append(plt.Line2D([0], [0], color="#222", lw=1.0, ls="--",
                                  label="setpoint"))
    handles.append(plt.Line2D([0], [0], color="#0a7", lw=1.3, ls=":",
                              label=f"SAC305 spec "
                                    f"({SAC305_PREHEAT_RATE}/{SAC305_RAMP_RATE} °C/s)"))
    if cool_run is not None:
        handles.append(plt.Line2D([0], [0], color="#1565c0", lw=1.3, ls="-.",
                                  label=f"cool ref ({COOL_REF_RATE:g} °C/s)"))
    for st in used_states:
        handles.append(mpatches.Patch(color=_STATE_COLORS[st], alpha=0.35,
                                      label=st))
    ax_t.legend(handles=handles, loc="lower right", fontsize=8, ncol=2)

    # Duty subplot.
    if ax_d is not None:
        d_t = [s.t    for s in samples if s.duty is not None]
        d_v = [s.duty for s in samples if s.duty is not None]
        if d_t:
            ax_d.fill_between(d_t, 0, d_v, color="#d2691e", alpha=0.5,
                              step="post", lw=0)
            ax_d.plot(d_t, d_v, color="#a0522d", lw=0.8, drawstyle="steps-post")
        ax_d.set_ylim(0, 105)
        ax_d.set_ylabel("Duty (%)")
        ax_d.grid(True, alpha=0.3)

    axes[-1].set_xlabel("Time (s)")
    fig.tight_layout()

    if save_path:
        fig.savefig(save_path, dpi=120)
        print(f"# saved plot: {save_path}")
    if show:
        plt.show()
    plt.close(fig)
    return True


def main():
    ap = argparse.ArgumentParser(description="Analyze a reflow / ramp_test CSV log.")
    ap.add_argument("csv", help="path to CSV log file")
    ap.add_argument("--save", metavar="PNG",
                    help="save plot to PNG (still opens an interactive window "
                         "unless --no-show is also given)")
    ap.add_argument("--no-show", action="store_true",
                    help="skip opening an interactive plot window "
                         "(use with --save for headless rendering)")
    ap.add_argument("--ascii", action="store_true",
                    help="force ASCII-only output, skip matplotlib entirely")
    ap.add_argument("--cap-duty", type=int, default=50,
                    help="PID output duty cap, percent (default 50, matches "
                         "PID_MAX_DUTY_PERCENT). Used to grade climb-stage "
                         "saturation.")
    args = ap.parse_args()

    path = Path(args.csv)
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
        print(f"# *** STALL: rate <0.15C/s for >=10s while duty>=35% and "
              f"T<SP-5C, starting at t={stall_t:.1f}s (T~{stall_T:.1f}C)")
        print(f"# *** Heaters were commanded hard but oven wasn't responding "
              f"— HARDWARE: open element / blown fuse / loose AC connection.")

    # Per-stage grading.
    stages = per_stage_stats(samples)
    print_stage_table(stages, cap_duty=args.cap_duty)

    if rates:
        print()
        print("# rate vs time (5s window, every ~10s):")
        last_t = None
        for t, r in rates:
            if last_t is None or t - last_t >= 10.0:
                print(f"#   t={t:5.1f}s  rate={r:+5.2f}C/s")
                last_t = t

    # Default: matplotlib plot. ASCII art is shown only when matplotlib is
    # missing or when the user explicitly asked for --ascii. The fallback
    # makes the script still useful over plain SSH or in a serial terminal.
    plotted = False
    if not args.ascii:
        plotted = plot_run(samples, path,
                           save_path=args.save,
                           show=not args.no_show)
    if not plotted:
        print()
        print("# === temp curve (ASCII) ===")
        print(ascii_graph(samples))


if __name__ == "__main__":
    main()
