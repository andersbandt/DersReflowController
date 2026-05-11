#!/usr/bin/env python3
"""Strip "# ..." comment lines from a serial-captured reflow CSV.

The firmware emits diagnostic output (state transitions, fault codes, boot
banner) on the same UART as the CSV stream, prefixed with "# " so the lines
are easy to filter out. This script does that filtering — pass a messy
serial capture in, get a clean CSV out.

Usage:
    python3 scripts/strip_log.py data/messy.csv > data/clean.csv
    python3 scripts/strip_log.py data/messy.csv | python3 scripts/analyze_run.py /dev/stdin
"""
import sys


def main():
    if len(sys.argv) != 2:
        print(f"usage: {sys.argv[0]} <csv>", file=sys.stderr)
        sys.exit(2)

    kept = dropped = 0
    with open(sys.argv[1]) as f:
        for line in f:
            if line.lstrip().startswith("#"):
                dropped += 1
            else:
                sys.stdout.write(line)
                kept += 1

    print(f"# kept {kept} data lines, dropped {dropped} comment lines",
          file=sys.stderr)


if __name__ == "__main__":
    main()
