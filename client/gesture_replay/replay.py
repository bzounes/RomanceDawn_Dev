#!/usr/bin/env python3
"""Replay the recordings in client/data through the firmware gesture code.

Usage:  python client/gesture_replay/replay.py     (needs gcc, no Python packages)

Run it after changing anything in lib/gestures to see the effect on detection.
A gesture recording is correct when exactly the one expected event is reported.
The recordings are 33 Hz, so results only approximate other sample rates.
"""
import csv
import subprocess
import tempfile
from collections import defaultdict
from pathlib import Path

HERE = Path(__file__).resolve().parent
DATA = HERE.parent / "data"
LIB = HERE.parents[1] / "lib" / "gestures"
SOURCES = ["gestures_common.c", "gestures_engine.c", "gestures_impulse.c", "gestures_twist.c"]
COLS = ("ax", "ay", "az", "gx", "gy", "gz")
EXPECTED = {"Single_Tap": (1, 0, 0), "Double_Tap": (0, 1, 0), "Shake": (0, 0, 1)}


def recordings():
    lines = []
    for path in sorted(DATA.glob("*/*.csv")):
        with open(path, newline="") as f:
            rows = list(csv.DictReader(f))
        if not rows:
            continue
        lines.append(f"F {path.parent.name}/{path.name}")
        for r in rows:
            lines.append(" ".join([r["ts"], *(r[c] for c in COLS)]))
        # hold still for 1 s so a tap near the end can still be reported
        acce = " ".join(rows[-1][c] for c in COLS[:3])
        for k in range(1, 34):
            lines.append(f"{int(rows[-1]['ts']) + k * 30000} {acce} 0 0 0")
    return "\n".join(lines) + "\n"


def main():
    with tempfile.TemporaryDirectory() as tmp:
        exe = str(Path(tmp) / "replay")
        subprocess.run(["gcc", "-O2", "-I", str(HERE / "stub"), "-I", str(LIB),
                        "-include", "mpu6050.h", str(HERE / "replay.c"),
                        *(str(LIB / s) for s in SOURCES), "-lm", "-o", exe], check=True)
        out = subprocess.run([exe], input=recordings(), text=True,
                             stdout=subprocess.PIPE, check=True).stdout
    results = defaultdict(list)
    for line in out.splitlines():
        name, *counts = line.rsplit(" ", 3)
        results[name.split("/")[0]].append(tuple(map(int, counts)))

    for gesture, want in EXPECTED.items():
        got = results.pop(gesture)
        print(f"{gesture:11s} {got.count(want)}/{len(got)} correct")
    print("False events in non-gesture recordings (single, double, shake):")
    total = [0, 0, 0]
    for name, got in results.items():
        sums = [sum(c) for c in zip(*got)]
        total = [a + b for a, b in zip(total, sums)]
        if any(sums):
            print(f"  {name:18s} {sums}")
    print(f"  {'total':18s} {total}")


if __name__ == "__main__":
    main()
