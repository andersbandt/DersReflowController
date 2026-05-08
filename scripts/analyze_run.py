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

    ax_t.set_ylabel("Temperature (°C)")
    ax_t.grid(True, alpha=0.3)
    ax_t.set_title(Path(csv_path).name)

    # Build a legend that mixes the line traces with state-color patches.
    handles = []
    handles.append(plt.Line2D([0], [0], color="#d2691e", lw=1.6, label="temp"))
    if has_sp:
        handles.append(plt.Line2D([0], [0], color="#222", lw=1.0, ls="--",
                                  label="setpoint"))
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
