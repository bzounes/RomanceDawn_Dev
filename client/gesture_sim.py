#!/usr/bin/env python3
"""Replay recorded IMU CSVs through the tap / double tap / shake detector.

This is a line-for-line Python copy of lib/gestures/gestures_impulse.c, so the
thresholds can be tuned on recorded data before flashing. The parameter names
match the IMP_* defines in gestures_impulse.h: when you change one here, change
it there too.

Usage:
    python gesture_sim.py data                  # score every folder in data/
    python gesture_sim.py data/Double_Tap       # score one folder
    python gesture_sim.py data/Double_Tap/Double_Tap_7.csv -v   # trace one file
    python gesture_sim.py data --set IMP_TAP_THRESH=0.3 --set IMP_TAP_GAP_US=450000

Scoring: a folder is treated as positive if its name starts with Single_Tap,
Double_Tap or Shake (e.g. Single_Tap, Single_Tap_50hz). A Single_Tap or
Double_Tap file passes if it produces exactly that one event. A Shake file
passes if it produces at least one SHAKE and nothing else. Every other folder
is a negative, and a file passes if it produces no events at all.

No third-party packages are needed.
"""
import argparse
import csv
import math
import os
import re
import sys

PARAMS = dict(
    IMP_TAP_THRESH=0.25,
    IMP_TAP_BG_RATIO=4.0,
    IMP_QUIET_GYRO=40.0,
    IMP_BG_TAU=0.10,
    IMP_GYRO_TAU=0.15,
    IMP_REFRACTORY_US=120000,
    IMP_PEAK_WIN_US=50000,
    IMP_CONFIRM_US=160000,
    IMP_POST_SKIP_US=90000,
    IMP_POST_GYRO=70.0,
    IMP_POST_JERK_RATIO=0.40,
    IMP_TAP_GAP_US=500000,
    IMP_TAP2_THRESH=0.15,
    IMP_TAP2_BG_RATIO=1.2,
    IMP_TAP2_POST_RATIO=0.70,
    IMP_SHAKE_TAU=0.25,
    IMP_SHAKE_ON=0.90,
    IMP_SHAKE_OFF=0.30,
    IMP_SHAKE_MIN_US=250000,
    IMP_SHAKE_HOLD_US=500000,
    IMP_WARMUP_US=300000,
)

NONE, SINGLE, DOUBLE, SHAKE = "NONE", "SINGLE_TAP", "DOUBLE_TAP", "SHAKE"
IDLE, RISING, ACTIVE = 0, 1, 2


def ema_alpha(dt, tau):
    return dt / (tau + dt) if dt > 0 else 0.0


class ImpulseDetector:
    def __init__(self, params=None, log=None):
        self.p = dict(PARAMS)
        if params:
            self.p.update(params)
        self.log = log  # callable(str) for tracing, or None
        self.have_prev = False
        self.prev = (0.0, 0.0, 0.0)
        self.t_start = 0
        self.jerk_bg = self.gyro_bg = self.shake_energy = 0.0
        self.pend = None  # dict(t, peak, gsum, jsum, n)
        self.tap_count = 0
        self.last_tap = 0
        self.refractory_until = 0
        self.shake_state = IDLE
        self.shake_t0 = 0
        self.shake_hold_until = 0

    def _log(self, t, msg):
        if self.log:
            self.log(f"{(t - self.t_start) / 1e6:7.3f}s  {msg}")

    def _in_train(self, t):
        return self.tap_count > 0 and (t - self.last_tap) <= self.p["IMP_TAP_GAP_US"]

    def _resolve(self):
        p, d = self.p, self.pend
        self.pend = None
        follow_up = self._in_train(d["t"])
        if d["n"] > 0:
            gm = d["gsum"] / d["n"]
            jm = d["jsum"] / d["n"]
            ratio = p["IMP_TAP2_POST_RATIO"] if follow_up else p["IMP_POST_JERK_RATIO"]
            if gm > p["IMP_POST_GYRO"] or jm > ratio * d["peak"]:
                self._log(d["t"], f"tap rejected: peak {d['peak']:.2f} post gyro {gm:.0f} "
                                  f"post jerk {jm:.2f} (limit {ratio * d['peak']:.2f})")
                return
        self.tap_count = self.tap_count + 1 if follow_up else 1
        self.last_tap = d["t"]
        self._log(d["t"], f"tap {self.tap_count} confirmed: peak {d['peak']:.2f}")

    def update(self, t, acce, gyro, dt):
        """t in microseconds, acce in g, gyro in dps, dt in seconds."""
        p = self.p
        if not self.have_prev:
            self.prev, self.have_prev, self.t_start = acce, True, t
            return NONE
        j = math.sqrt(sum((a - b) ** 2 for a, b in zip(acce, self.prev)))
        self.prev = acce
        gm = math.sqrt(sum(g * g for g in gyro))

        jerk_bg, gyro_bg = self.jerk_bg, self.gyro_bg
        self.jerk_bg += ema_alpha(dt, p["IMP_BG_TAU"]) * (j - self.jerk_bg)
        self.gyro_bg += ema_alpha(dt, p["IMP_GYRO_TAU"]) * (gm - self.gyro_bg)
        self.shake_energy += ema_alpha(dt, p["IMP_SHAKE_TAU"]) * (j - self.shake_energy)

        if t - self.t_start < p["IMP_WARMUP_US"]:
            return NONE

        ev = NONE
        if self.shake_state == IDLE:
            if self.shake_energy > p["IMP_SHAKE_ON"]:
                self.shake_state, self.shake_t0 = RISING, t
        elif self.shake_state == RISING:
            if self.shake_energy < 0.7 * p["IMP_SHAKE_ON"]:
                self.shake_state = IDLE
            elif t - self.shake_t0 >= p["IMP_SHAKE_MIN_US"]:
                self.shake_state = ACTIVE
                ev = SHAKE
        else:
            if self.shake_energy < p["IMP_SHAKE_OFF"]:
                self.shake_state = IDLE
                self.shake_hold_until = t + p["IMP_SHAKE_HOLD_US"]
        if self.shake_state == ACTIVE or t < self.shake_hold_until:
            self.tap_count = 0
            self.pend = None
            return ev

        follow_up = self._in_train(t)
        th = p["IMP_TAP2_THRESH"] if follow_up else p["IMP_TAP_THRESH"]
        k = p["IMP_TAP2_BG_RATIO"] if follow_up else p["IMP_TAP_BG_RATIO"]
        candidate = (t >= self.refractory_until and j > th and j > k * jerk_bg
                     and (follow_up or gyro_bg < p["IMP_QUIET_GYRO"]))

        if self.pend is not None:
            if candidate:
                self._resolve()
            else:
                d = self.pend
                if t - d["t"] >= p["IMP_POST_SKIP_US"]:
                    d["gsum"] += gm
                    d["jsum"] += j
                    d["n"] += 1
                elif t - d["t"] <= p["IMP_PEAK_WIN_US"] and j > d["peak"]:
                    d["peak"] = j
                if t - d["t"] >= p["IMP_CONFIRM_US"]:
                    self._resolve()
        if candidate:
            self.pend = dict(t=t, peak=j, gsum=0.0, jsum=0.0, n=0)
            self.refractory_until = t + p["IMP_REFRACTORY_US"]
            self._log(t, f"tap candidate: jerk {j:.2f} bg {jerk_bg:.2f} gyro bg {gyro_bg:.0f}")

        if self.pend is None and self.tap_count > 0 and t - self.last_tap > p["IMP_TAP_GAP_US"]:
            if self.tap_count == 1:
                ev = SINGLE
            elif self.tap_count == 2:
                ev = DOUBLE
            else:
                self._log(t, f"{self.tap_count} taps ignored")
            self.tap_count = 0
        return ev


def load_csv(path):
    """Return a list of (ts_us, (ax, ay, az), (gx, gy, gz)) from a client CSV."""
    rows = []
    with open(path, newline="") as fh:
        for r in csv.DictReader(fh):
            rows.append((int(float(r["ts"])),
                         (float(r["ax"]), float(r["ay"]), float(r["az"])),
                         (float(r["gx"]), float(r["gy"]), float(r["gz"]))))
    return rows


def run_file(path, params=None, log=None, tail_s=1.0):
    """Run one recording; returns [(time_s, event)]. tail_s seconds of stillness
    are appended so a tap near the end of the file still gets reported."""
    rows = load_csv(path)
    if len(rows) < 2:
        return []
    det = ImpulseDetector(params, log)
    period = (rows[-1][0] - rows[0][0]) / (len(rows) - 1)
    t_last, a_last = rows[-1][0], rows[-1][1]
    n_tail = int(tail_s * 1e6 / period)
    rows = rows + [(t_last + int((i + 1) * period), a_last, (0.0, 0.0, 0.0)) for i in range(n_tail)]
    events, prev_t = [], None
    for t, a, g in rows:
        dt = 0.0 if prev_t is None else (t - prev_t) / 1e6
        prev_t = t
        ev = det.update(t, a, g, dt)
        if ev != NONE:
            events.append(((t - rows[0][0]) / 1e6, ev))
            if log:
                log(f"{(t - rows[0][0]) / 1e6:7.3f}s  >>> {ev}")
    return events


def expected(folder):
    name = os.path.basename(os.path.normpath(folder))
    for prefix, ev in (("Single_Tap", SINGLE), ("Double_Tap", DOUBLE), ("Shake", SHAKE)):
        if name.lower().startswith(prefix.lower()):
            return ev
    return None


def file_key(path):
    m = re.search(r"_(\d+)\.csv$", path)
    return (int(m.group(1)) if m else 0, path)


def score_folder(folder, params=None, show_fail=False):
    files = sorted((os.path.join(folder, f) for f in os.listdir(folder) if f.endswith(".csv")),
                   key=file_key)
    if not files:
        return None
    exp = expected(folder)
    ok, hist, fails = 0, {}, []
    for f in files:
        evs = [e for _, e in run_file(f, params)]
        if exp == SHAKE:
            good = bool(evs) and set(evs) == {SHAKE}
        elif exp is None:
            good = not evs
        else:
            good = evs == [exp]
        ok += good
        key = "+".join(evs) or "none"
        hist[key] = hist.get(key, 0) + 1
        if not good:
            fails.append(os.path.basename(f))
    return ok, len(files), exp, hist, fails


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("path", help="data folder, gesture folder, or a single CSV")
    ap.add_argument("-v", "--verbose", action="store_true", help="trace detector decisions")
    ap.add_argument("--fails", action="store_true", help="list files that fail")
    ap.add_argument("--set", action="append", default=[], metavar="NAME=VALUE",
                    help="override a parameter, e.g. IMP_TAP_THRESH=0.3")
    args = ap.parse_args()

    params = {}
    for s in args.set:
        k, v = s.split("=", 1)
        if k not in PARAMS:
            sys.exit(f"unknown parameter {k}; known: {', '.join(PARAMS)}")
        params[k] = type(PARAMS[k])(float(v))

    if os.path.isfile(args.path):
        evs = run_file(args.path, params, print if args.verbose else None)
        print(f"{os.path.basename(args.path)}: {[e for _, e in evs] or 'no events'}")
        return

    subdirs = sorted(d for d in os.listdir(args.path) if os.path.isdir(os.path.join(args.path, d)))
    folders = [os.path.join(args.path, d) for d in subdirs] or [args.path]
    tot_pos = [0, 0]
    tot_neg = [0, 0]
    for folder in folders:
        r = score_folder(folder, params)
        if r is None:
            continue
        ok, n, exp, hist, fails = r
        acc = tot_neg if exp is None else tot_pos
        acc[0] += ok
        acc[1] += n
        top = ", ".join(f"{k} x{v}" for k, v in sorted(hist.items(), key=lambda kv: -kv[1])[:4])
        label = "expect " + (exp or "nothing")
        print(f"{os.path.basename(folder):22s} {ok:4d}/{n:<4d} {label:20s} {top}")
        if args.fails and fails:
            print("    fails:", " ".join(fails))
    if tot_pos[1]:
        print(f"\ngestures detected correctly: {tot_pos[0]}/{tot_pos[1]}")
    if tot_neg[1]:
        print(f"non-gesture files with no false event: {tot_neg[0]}/{tot_neg[1]}")


if __name__ == "__main__":
    main()
