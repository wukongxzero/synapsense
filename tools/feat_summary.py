#!/usr/bin/env python3
"""Summarise recorded SynapSense serial logs to tune the S4 detector thresholds.

Record one log per activity with the watch on the wrist (RECORD_CSV on), e.g.
    pio device monitor -b 115200 > logs/rest.log        (Ctrl+C after ~60 s)
    ... walking.log, typing.log, brushing.log, shaking.log
Then:
    python3 tools/feat_summary.py logs/*.log

For each log it reads the '#FEAT,...' lines (one per 1.25 s window) and prints the spread of
rms_g and dom_hz, how many windows are candidates with the thresholds currently in
src/detector.h, and how many alerts the firmware raised (#ALERT lines).
Goal: shaking -> nearly all windows candidates, >= 1 alert; everything else -> 0 alerts.
"""
import re
import statistics as st
import sys
from pathlib import Path

HDR = Path(__file__).resolve().parent.parent / "src" / "detector.h"


def thresholds():
    txt = HDR.read_text()
    get = lambda name: float(re.search(rf"{name}\s*=\s*([0-9.]+)f?", txt).group(1))
    return {k: get(k) for k in ("RMS_ON_G", "RMS_OFF_G", "BAND_LO_HZ", "BAND_HI_HZ", "CONFIRM_WINDOWS")}


def parse(path):
    feats, alerts = [], 0
    for line in Path(path).read_text(errors="ignore").splitlines():
        if line.startswith("#ALERT"):
            alerts += 1
        elif line.startswith("#FEAT,"):
            kv = dict(p.split("=", 1) for p in line[6:].split(",") if "=" in p)
            feats.append(kv)
    return feats, alerts


def pct(xs, q):
    xs = sorted(xs)
    return xs[min(len(xs) - 1, int(q * (len(xs) - 1) + 0.5))] if xs else float("nan")


def main(paths):
    th = thresholds()
    print(f"thresholds from {HDR.name}: rms_on={th['RMS_ON_G']} rms_off={th['RMS_OFF_G']} "
          f"band={th['BAND_LO_HZ']}-{th['BAND_HI_HZ']} Hz confirm={int(th['CONFIRM_WINDOWS'])}\n")
    print(f"{'log':<22}{'win':>5}{'valid':>7}{'rms p10/p50/p90 (g)':>24}{'dom_hz p50':>12}"
          f"{'cand %':>8}{'max run':>9}{'alerts':>8}")
    for p in paths:
        feats, alerts = parse(p)
        valid = [f for f in feats if f.get("valid") == "1"]
        rms = [float(f["rms_g"]) for f in valid]
        hz = [float(f["dom_hz"]) for f in valid]
        cand = [r > th["RMS_ON_G"] and th["BAND_LO_HZ"] <= h <= th["BAND_HI_HZ"] for r, h in zip(rms, hz)]
        run = best = 0
        for c in cand:
            run = run + 1 if c else 0
            best = max(best, run)
        cpct = 100 * sum(cand) / len(cand) if cand else 0
        print(f"{Path(p).name:<22}{len(feats):>5}{len(valid):>7}"
              f"{pct(rms, .1):>8.3f}/{pct(rms, .5):.3f}/{pct(rms, .9):.3f}"
              f"{(st.median(hz) if hz else float('nan')):>12.2f}{cpct:>8.0f}{best:>9}{alerts:>8}")
    print("\nmax run >= confirm on a non-seizure log = a false alarm: raise rms_on or narrow the band.")


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    main(sys.argv[1:])
