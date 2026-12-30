#!/usr/bin/env python3
"""Offline analysis, training and scoring for the gesture recordings in data/Active.

Install:  pip install numpy pandas scipy scikit-learn matplotlib

    python client/gesture_analysis.py quality              # check every recording for problems
    python client/gesture_analysis.py calibrate            # sensor offsets and LED map
    python client/gesture_analysis.py train                # cross-validate, then write the C parameters
    python client/gesture_analysis.py evaluate             # run the detectors over every recording
    python client/gesture_analysis.py evaluate --firmware  # same, through the real C code (needs gcc or clang)
    python client/gesture_analysis.py plot data/Active/Single_Tap/Single_Tap_1.csv
    python client/gesture_analysis.py figures              # figures used by the report

The signal chain here mirrors lib/gestures: Motion = gestures_motion.c, tap candidates =
gestures_tap.c, windows = gestures_window.c, detect() = the engine and the per-gesture files.
All tuning lives in PARAMS and in the trained models. "train" exports both to
lib/gestures/gestures_params.h, so do not edit that header by hand.
"""
import argparse
import math
import os
import subprocess
import sys
import tempfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parent.parent
DATA = ROOT / "data" / "Active"
HEADER = ROOT / "lib" / "gestures" / "gestures_params.h"

NONE, CW, CCW, SINGLE, DOUBLE, SHAKE = range(6)
NAMES = ["none", "twist CW", "twist CCW", "single tap", "double tap", "shake"]

# --- tuning, exported to gestures_params.h: name -> (value, comment) ---
PARAMS = {
    # sensor calibration, from "calibrate". Specific to this MPU6050
    "CAL_ACC_BIAS_X": (0.0369, "g"), "CAL_ACC_BIAS_Y": (-0.0183, "g"), "CAL_ACC_BIAS_Z": (-0.0654, "g"),
    "CAL_ACC_SCALE_X": (1.0009, ""), "CAL_ACC_SCALE_Y": (1.0039, ""), "CAL_ACC_SCALE_Z": (0.9803, ""),
    "CAL_GYR_BIAS_X": (-1.47, "dps"), "CAL_GYR_BIAS_Y": (0.57, "dps"), "CAL_GYR_BIAS_Z": (-0.565, "dps"),
    # the training data clipped here, so live data is clipped to match
    "ACC_CLIP": (2.0, "g, per axis"), "GYR_CLIP": (250.0, "dps, per axis"),
    "GRAV_TAU": (1.0, "s, pull of the accelerometer on the gravity estimate"),
    "GRAV_GATE": (0.15, "g, only while |a| is this close to 1 g"),
    "MAX_GAP_S": (0.03, "s, a longer gap between samples gives no jerk"),
    # tap candidates
    "TAP_TRIGGER": (0.35, "g per sample, jerk that starts a candidate"),
    "TAP_PRE": (30, "samples of history checked before the spike"),
    "TAP_PRE_SKIP": (2, "samples right before the spike left out"),
    "TAP_PEAK": (9, "samples the jerk peak may take"),
    "TAP_GYR_PEAK": (13, "samples the gyro peak may take"),
    "TAP_TAIL": (10, "sample where the ringing check starts"),
    "TAP_POST": (20, "samples after the spike before the decision"),
    "TAP_REARM": (24, "samples before a new candidate can start"),
    # tap decisions, in log-odds of the tap model
    "SINGLE_MIN": (0.5, "log-odds a lone tap needs"),
    "DOUBLE_MIN_EACH": (-2.5, "log-odds each half of a double tap needs"),
    "DOUBLE_MIN_SUM": (0.0, "log-odds both halves need together"),
    "DOUBLE_GAP_MIN_US": (150000, "us between the taps"),
    "DOUBLE_GAP_MAX_US": (450000, "us between the taps, also the wait before a single tap"),
    # windows, in blocks of samples
    "BLOCK": (10, "samples per block"),
    "SHAKE_BLOCKS": (15, "0.75 s"), "TWIST_BLOCKS": (20, "1 s"),
    "SHAKE_ON": (2.0, "log-odds"), "SHAKE_OFF": (-3.0, "log-odds"),
    "SHAKE_ON_BLOCKS": (4, "blocks in a row above SHAKE_ON"),
    "SHAKE_HOLD_US": (500000, "us, taps ignored this long after a shake"),
    "SHAKE_HARD_JERK": (0.44, "g per sample, mean jerk that separates a hard from a gentle shake"),
    "TWIST_ON": (2.5, "log-odds"), "TWIST_OFF": (-1.5, "log-odds"),
    "TWIST_ON_BLOCKS": (3, "blocks in a row above TWIST_ON"),
    "TWIST_MIN_RATE": (8.0, "dps, slowest mean yaw that counts"),
}
P = {k: v[0] for k, v in PARAMS.items()}

TAP_FEATURES = ["ln_jerk_peak", "ln_gyro_peak", "ln_gyro_before", "ln_jerk_before", "ln_jerk_tail"]
SHAKE_FEATURES = ["ln_lin", "ln_gyro", "coherence", "ln_jerk"]
TWIST_FEATURES = ["ln_yaw", "yaw_coherence", "ln_perp", "yaw_share", "ln_lin", "ln_horiz", "ln_ripple",
                  "ln_jerk", "ln_lin_mean"]
MODELS = {"TAP": TAP_FEATURES, "SHAKE": SHAKE_FEATURES, "TWIST": TWIST_FEATURES}
HOLDOUT = "Double_Tap_Pilot"  # the only taps recorded at the documented +/- 8 g range


# --- loading ---

def recordings(root=DATA):
    """[(set name, number, path)], sets named by folder."""
    out = [(str(f.parent.relative_to(root)).replace(os.sep, "/"), int(f.stem.rsplit("_", 1)[1]), f)
           for f in Path(root).rglob("*.csv") if f.stem.rsplit("_", 1)[-1].isdigit()]
    return sorted(out, key=lambda r: r[:2])


def pmap(fn, items):
    with ProcessPoolExecutor() as pool:
        return list(pool.map(fn, items, chunksize=8))


def read(path):
    return pd.read_csv(path)


# --- signal chain (gestures_motion.c) ---

class Motion:
    """Calibrated signals. Arrays with one entry per sample."""

    def __init__(self, d):
        self.ts = d.ts.to_numpy(np.int64)
        bias = np.array([P[f"CAL_ACC_BIAS_{k}"] for k in "XYZ"])
        scale = np.array([P[f"CAL_ACC_SCALE_{k}"] for k in "XYZ"])
        gbias = np.array([P[f"CAL_GYR_BIAS_{k}"] for k in "XYZ"])
        self.a = (d[["ax", "ay", "az"]].to_numpy().clip(-P["ACC_CLIP"], P["ACC_CLIP"]) - bias) * scale
        self.w = d[["gx", "gy", "gz"]].to_numpy().clip(-P["GYR_CLIP"], P["GYR_CLIP"]) - gbias
        self.dt = np.r_[0.0, np.diff(self.ts) / 1e6]
        self.jerk = np.r_[0.0, np.linalg.norm(np.diff(self.a, axis=0), axis=1)]
        self.jerk[self.dt > P["MAX_GAP_S"]] = 0.0
        self.gyro = np.linalg.norm(self.w, axis=1)
        self.up = self._gravity()
        self.yaw = (self.w * self.up).sum(1)                   # dps about vertical, + = CCW from above
        self.perp2 = np.maximum(self.gyro ** 2 - self.yaw ** 2, 0)
        self.lin = self.a - self.up                            # acceleration without gravity, g
        self.lin2 = (self.lin ** 2).sum(1)
        self.horiz2 = np.maximum(self.lin2 - (self.lin * self.up).sum(1) ** 2, 0)

    def _gravity(self):
        # plain floats: numpy is far slower on single vectors
        x, y, z = self.a[0] / np.linalg.norm(self.a[0])
        up, rad = [], math.pi / 180
        for (ax, ay, az), (wx, wy, wz), dt in zip(self.a.tolist(), self.w.tolist(), self.dt.tolist()):
            wx, wy, wz = wx * rad * dt, wy * rad * dt, wz * rad * dt
            x, y, z = x - (wy * z - wz * y), y - (wz * x - wx * z), z - (wx * y - wy * x)
            n = math.sqrt(ax * ax + ay * ay + az * az)
            if abs(n - 1) < P["GRAV_GATE"]:
                k = min(dt / P["GRAV_TAU"], 1.0)
                x, y, z = x + k * (ax / n - x), y + k * (ay / n - y), z + k * (az / n - z)
            n = math.sqrt(x * x + y * y + z * z)
            x, y, z = x / n, y / n, z / n
            up.append((x, y, z))
        return np.array(up)


# --- features (gestures_tap.c, gestures_window.c) ---

def tap_candidates(m):
    """One row per jerk spike: start sample, sample of the decision, features."""
    rows, i, n = [], P["TAP_PRE"], len(m.ts)
    j, g, pre, post = m.jerk, m.gyro, P["TAP_PRE"], P["TAP_POST"]
    while i + post < n:
        if j[i] <= P["TAP_TRIGGER"]:
            i += 1
            continue
        before = slice(i - pre, i - P["TAP_PRE_SKIP"])
        rows.append((i, i + post,
                     math.log(j[i:i + P["TAP_PEAK"]].max() + 0.05),
                     math.log(g[i:i + P["TAP_GYR_PEAK"]].max() + 5),
                     math.log(g[before].mean() + 5),
                     math.log(j[before].mean() + 0.01),
                     math.log(j[i + P["TAP_TAIL"]:i + post + 1].mean() + 0.01)))
        i += P["TAP_REARM"]
    return pd.DataFrame(rows, columns=["i", "end"] + TAP_FEATURES).astype(
        {"i": int, "end": int, **dict.fromkeys(TAP_FEATURES, float)})


def window_features(m, blocks):
    """One row per finished block, once the window is full."""
    b = P["BLOCK"]
    k = len(m.ts) // b
    def roll(x):
        """Mean of x over the window ending at each block."""
        x = np.asarray(x)[:k * b]
        s = x.reshape(k, b, *x.shape[1:]).mean(1)
        c = np.concatenate([np.zeros((1,) + s.shape[1:]), np.cumsum(s, 0)])
        return (c[blocks:] - c[:-blocks]) / blocks
    if k < blocks:
        return pd.DataFrame(columns=["end", "yaw", "raw_lin", "raw_jerk"] + SHAKE_FEATURES + TWIST_FEATURES)
    ym = m.yaw[:k * b].reshape(k, b).mean(1)
    step = np.r_[0.0, np.diff(ym) ** 2]
    sc = np.r_[0.0, np.cumsum(step)]
    ripple = np.sqrt((sc[blocks:] - sc[1:k - blocks + 2]) / (blocks - 1))
    lin, horiz = np.sqrt(roll(m.lin2)), np.sqrt(roll(m.horiz2))
    gyro, perp = np.sqrt(roll(m.gyro ** 2)), np.sqrt(roll(m.perp2))
    yaw, jerk = roll(m.yaw), roll(m.jerk)
    ay = np.abs(yaw)
    f = pd.DataFrame({
        "end": np.arange(blocks, k + 1) * b - 1, "yaw": yaw, "raw_lin": lin, "raw_jerk": jerk,
        "ln_lin": np.log(lin + 0.02), "ln_gyro": np.log(gyro + 5),
        "coherence": np.linalg.norm(roll(m.w), axis=1) / (roll(m.gyro) + 2),
        "ln_jerk": np.log(jerk + 0.01), "ln_yaw": np.log(ay + 3),
        "yaw_coherence": ay / (roll(np.abs(m.yaw)) + 1), "ln_perp": np.log(perp + 3),
        "yaw_share": ay / (np.sqrt(ay ** 2 + perp ** 2) + 3), "ln_horiz": np.log(horiz + 0.02),
        "ln_ripple": np.log(ripple + 1), "ln_lin_mean": np.log(np.linalg.norm(roll(m.lin), axis=1) + 0.02)})
    return f


def extract(rec):
    """Everything the decision step needs from one recording."""
    name, num, path = rec
    d = read(path)
    m = Motion(d)
    return {"set": name, "num": num, "ts": m.ts, "tap": tap_candidates(m),
            "shake": window_features(m, P["SHAKE_BLOCKS"]), "twist": window_features(m, P["TWIST_BLOCKS"]),
            "lin": np.sqrt(m.lin2), "logged": d.gest.to_numpy()}


# --- labels. The recordings have none, so they are inferred from the set name ---

def twist_sign(name):
    return 1 if name.endswith("_CCW") else -1 if name.endswith("_CW") else 0


def label(r):
    """1 = gesture, 0 = not, -1 = unclear and left out of training."""
    name, tap = r["set"], r["tap"]
    y = np.zeros(len(tap), int)
    if name == "Single_Tap" and len(tap):
        y[:] = -1
        y[tap.ln_jerk_peak.to_numpy().argmax()] = 1
    elif name.startswith("Double_Tap"):
        y[:] = -1  # the strongest pair is the double tap
        pk, i = tap.ln_jerk_peak.to_numpy(), tap.i.to_numpy()
        pairs = [(min(pk[a], pk[b]), a, b) for a in range(len(i)) for b in range(a + 1, len(i))
                 if 24 <= i[b] - i[a] <= 160]
        if pairs:
            y[list(max(pairs)[1:])] = 1
    w = r["shake"]
    ys = np.zeros(len(w), int)
    if name.startswith("Twist_Shake"):
        active = np.convolve(r["lin"], np.ones(60) / 60, "same") > 0.5
        full = P["SHAKE_BLOCKS"] * P["BLOCK"]
        part = np.array([active[e - full + 1:e + 1].mean() for e in w.end])
        ys = np.where(part > 0.95, 1, np.where(part < 0.02, 0, -1))
    w = r["twist"]
    s = twist_sign(name)
    yt = np.zeros(len(w), int)
    if s:
        yt = np.where((w.yaw * s > P["TWIST_MIN_RATE"]) & (w.yaw_coherence > 0.6), 1, -1).astype(int)
    if name.startswith(("LED_Map", "Stationary")):
        yt[:] = -1  # moving the globe between poses is neither a gesture nor everyday handling
    return {"TAP": y, "SHAKE": ys, "TWIST": yt}


# --- models: logistic regression, stored as weights on the raw features ---

def fit(recs, which):
    from sklearn.linear_model import LogisticRegression
    cols = MODELS[which]
    x = np.concatenate([r[which.lower()][cols].to_numpy(float) for r in recs])
    y = np.concatenate([r["label"][which] for r in recs])
    x, y = x[y >= 0], y[y >= 0]
    mu, sd = x.mean(0), x.std(0)
    lr = LogisticRegression(max_iter=2000, class_weight=None if which == "TAP" else "balanced")
    lr.fit((x - mu) / sd, y)
    w = lr.coef_[0] / sd
    return w, float(lr.intercept_[0] - (w * mu).sum())


def fit_all(recs):
    return {k: fit(recs, k) for k in MODELS}


def score(models, which, table):
    w, b = models[which]
    return table[MODELS[which]].to_numpy(float) @ w + b


# --- decisions (gestures_engine.c and the per-gesture files) ---

def detect(r, models):
    """Replay the decision logic. Returns ([(sample, gesture, hard)], twist state per sample)."""
    ts, n = r["ts"], len(r["ts"])
    tap = {int(e): (int(i), s) for i, e, s in zip(r["tap"].i, r["tap"].end, score(models, "TAP", r["tap"]))}
    starts = {i: e for e, (i, _) in tap.items()}
    shake = dict(zip(r["shake"].end, zip(score(models, "SHAKE", r["shake"]), r["shake"].raw_jerk)))
    twist = dict(zip(r["twist"].end, zip(score(models, "TWIST", r["twist"]), r["twist"].yaw)))
    events, state, last_shake = [], np.zeros(n, int), 0
    first, lockout, open_end = None, 0, -1
    shaking, run, hold = False, 0, 0
    tw, trun = NONE, 0
    for k in range(n):
        t = ts[k]
        open_end = starts.get(k, open_end)  # a candidate is being measured until this sample
        if k in shake:
            s, jerk = shake[k]
            if shaking:
                events[last_shake][2] |= bool(jerk > P["SHAKE_HARD_JERK"])  # only clear once it is under way
                if s < P["SHAKE_OFF"]:
                    shaking, run, hold = False, 0, t + P["SHAKE_HOLD_US"]
            else:
                run = run + 1 if s > P["SHAKE_ON"] else 0
                if run >= P["SHAKE_ON_BLOCKS"]:
                    shaking = True
                    last_shake = len(events)
                    events.append([k, SHAKE, bool(jerk > P["SHAKE_HARD_JERK"])])
        if k in twist:
            s, yaw = twist[k]
            now = CCW if yaw > 0 else CW
            ok = abs(yaw) >= P["TWIST_MIN_RATE"]
            if tw != NONE and (s < P["TWIST_OFF"] or not ok or now != tw):
                tw, trun = NONE, 0
            elif tw == NONE:
                trun = trun + 1 if ok and s > P["TWIST_ON"] else 0
                if trun >= P["TWIST_ON_BLOCKS"]:
                    tw = now
        if shaking or t < hold:
            first, tw, trun = None, NONE, 0
        else:
            if k in tap:
                i, s = tap[k]
                if ts[i] >= lockout and s >= P["DOUBLE_MIN_EACH"]:
                    if first and P["DOUBLE_GAP_MIN_US"] <= ts[i] - first[0] <= P["DOUBLE_GAP_MAX_US"] \
                            and s + first[1] >= P["DOUBLE_MIN_SUM"]:
                        events.append([k, DOUBLE, False])
                        first, lockout = None, ts[i] + P["DOUBLE_GAP_MAX_US"]
                    elif not first or s > first[1]:
                        first = (ts[i], s)
            if first and t - first[0] > P["DOUBLE_GAP_MAX_US"] and k >= open_end:
                if first[1] >= P["SINGLE_MIN"]:
                    events.append([k, SINGLE, False])
                first = None
        state[k] = tw
    return events, state


# --- scoring ---

def summarize(results):
    """results: [(set, number, ts, events, twist state)] -> one row per set."""
    rows = []
    for name, num, ts, ev, st in results:
        kinds = [e[1] for e in ev]
        want = {"Single_Tap": [SINGLE], "Double_Tap": [DOUBLE], HOLDOUT: [DOUBLE]}.get(name)
        s = twist_sign(name)
        right = st == (CCW if s > 0 else CW)
        on = np.flatnonzero(right)
        if want:
            ok = [k for k in kinds] == want
        elif name.startswith("Twist_Shake"):
            hard = [e[2] for e in ev if e[1] == SHAKE]
            ok = kinds == [SHAKE] and hard[0] == name.endswith("Hard")
        elif s:
            ok = len(on) > 0 and not (st == (CW if s > 0 else CCW)).any() and not kinds
        else:
            ok = not kinds and not st.any()
        rows.append(dict(set=name.split("/")[0], files=1, correct=ok, single=kinds.count(SINGLE),
                         double=kinds.count(DOUBLE), shake=kinds.count(SHAKE), minutes=(ts[-1] - ts[0]) / 6e7,
                         twist=(st != NONE).mean(), wrong_way=((st != NONE) & ~right).mean() if s else 0.0,
                         twist_files=st.any(), first_on=(ts[on[0]] - ts[0]) / 1e6 if s and len(on) else np.nan))
    t = pd.DataFrame(rows)
    g = t.groupby("set").agg(files=("files", "sum"), correct=("correct", "sum"), single=("single", "sum"),
                             double=("double", "sum"), shake=("shake", "sum"), twist_files=("twist_files", "sum"),
                             twist_pct=("twist", lambda x: 100 * x.mean()),
                             wrong_pct=("wrong_way", lambda x: 100 * x.mean()),
                             first_on_s=("first_on", "median"))
    return t, g


def logged_result(r):
    """What the firmware reported while recording, as a baseline."""
    g = r["logged"]
    new = (g != np.r_[0, g[:-1]]) & (g >= SINGLE)
    return r["set"], r["num"], r["ts"], [(k, int(g[k]), False) for k in np.flatnonzero(new)], np.where(g < SINGLE, g, 0)


def run_all(recs, models):
    return [(r["set"], r["num"], r["ts"], *detect(r, models)) for r in recs]


def load_all(root=DATA):
    recs = pmap(extract, recordings(root))
    for r in recs:
        r["label"] = label(r)
    return recs


def cross_validate(recs, folds=5):
    """Score each recording with models that never saw it. The holdout set is never trained on."""
    seen, out = {}, []
    for r in recs:
        seen[r["set"]] = k = seen.get(r["set"], -1) + 1
        r["fold"] = k % folds
    margins = {k: ([], []) for k in MODELS}
    for f in range(folds):
        m = fit_all([r for r in recs if r["fold"] != f and r["set"] != HOLDOUT])
        test = [r for r in recs if r["fold"] == f]
        out += run_all(test, m)
        for k in MODELS:
            for r in test:
                y = r["label"][k]
                margins[k][0].append(y[y >= 0])
                margins[k][1].append(score(m, k, r[k.lower()])[y >= 0])
    return out, {k: tuple(map(np.concatenate, v)) for k, v in margins.items()}


# --- export ---

def write_header(models, path=HEADER):
    lines = ["//", "// gestures_params.h",
             "// Written by client/gesture_analysis.py train. Do not edit by hand:",
             "// change PARAMS in that script and run it again.", "//",
             "#ifndef GESTURES_PARAMS_H", "#define GESTURES_PARAMS_H", "",
             "// not every file that includes this uses every model",
             "#define GP_CONST static const float __attribute__((unused))", ""]
    for k, (v, note) in PARAMS.items():
        text = f"{v!r}f" if isinstance(v, float) else str(v)
        if text.startswith("-"):
            text = f"({text})"
        lines.append(f"#define GP_{k:<20} {text}" + (f"  // {note}" if note else ""))
    for k, cols in MODELS.items():
        w, b = models[k]
        lines += ["", f"// {k.lower()} model: log-odds = bias + sum(weight * feature)",
                  f"#define GP_{k}_NFEAT {len(cols)}", f"GP_CONST GP_{k}_BIAS = {b:.6f}f;",
                  f"GP_CONST GP_{k}_WEIGHT[GP_{k}_NFEAT] = {{"]
        lines += [f"    {x:.6f}f,  // {c}" for x, c in zip(w, cols)] + ["};"]
    path.write_text("\n".join(lines + ["", "#endif", ""]))


def read_header(path=HEADER):
    """The models as shipped in the firmware."""
    import re
    s, out = path.read_text(), {}
    for k in MODELS:
        b = float(re.search(rf"GP_{k}_BIAS = (\S+)f;", s)[1])
        body = re.search(rf"GP_{k}_WEIGHT\[GP_{k}_NFEAT\] = \{{(.*?)\}};", s, re.S)[1]
        out[k] = (np.array([float(x) for x in re.findall(r"^\s*(\S+)f,", body, re.M)]), b)
    return out


# --- the real C code ---

def build_firmware(work):
    sys.path.insert(0, str(ROOT / "sim"))
    import shutil
    from simulate import STUB_HEADERS
    for h in STUB_HEADERS:
        f = work / "stubs" / h
        f.parent.mkdir(parents=True, exist_ok=True)
        f.write_text('#include "esp_stub.h"\n')
    cc = os.environ.get("CC") or next((c for c in ("cc", "gcc", "clang") if shutil.which(c)), None)
    if not cc:
        sys.exit("no C compiler found. Install gcc or clang, or set CC")
    exe = work / ("replay.exe" if os.name == "nt" else "replay")
    src = [f for f in sorted((ROOT / "lib/gestures").glob("*.c")) if f.name != "gestures.c"]
    inc = [work / "stubs", ROOT / "sim", ROOT / "lib/gestures", ROOT / "lib/espressif__mpu6050/include"]
    cmd = [cc, "-std=gnu17", "-O2", "-Wall", "-Wextra", "-o", str(exe), str(ROOT / "sim/replay.c"), *map(str, src)]
    for i in inc:
        cmd += ["-I", str(i)]
    r = subprocess.run(cmd + ["-lm"], capture_output=True, text=True)
    if r.returncode:
        sys.exit(r.stderr)
    return exe


def replay(job):
    exe, (name, num, path) = job
    r = subprocess.run([str(exe), str(path)], capture_output=True, text=True, check=True)
    g = np.array([l.split() for l in r.stdout.splitlines()], int)
    at = np.flatnonzero(g[:, 0] >= SINGLE)
    ev = [[int(k), int(g[k, 0]), bool(g[k, 0] == SHAKE and g[k:end, 1].any())] for k, end in zip(at, [*at[1:], len(g)])]
    return name, num, read(path).ts.to_numpy(np.int64), ev, g[:, 2]


# --- commands ---

def show(title, table):
    print(f"\n{title}\n{table.round(1).to_string()}")


def quality_row(rec):
    name, num, path = rec
    d = read(path)
    dt = np.diff(d.ts) / 1e3
    raw, val = d[["rax", "ray", "raz"]].to_numpy(float).ravel(), d[["ax", "ay", "az"]].to_numpy().ravel()
    lsb = np.median(raw[np.abs(raw) > 500] / val[np.abs(raw) > 500])
    full = lambda c: 100 * (np.abs(d[c]) >= 32760).any(axis=1).mean()
    return dict(set=name, num=num, start=d.host_time[0], uptime_s=d.ts[0] / 1e6, samples=len(d),
                range_g=round(32768 / lsb), dt_ms=np.median(dt), max_gap_ms=dt.max(),
                lost=int((np.round(dt / 5) - 1).clip(0).sum()),
                acc_clip_pct=full(["rax", "ray", "raz"]), gyro_clip_pct=full(["rgx", "rgy", "rgz"]))


def cmd_quality(args):
    q = pd.DataFrame(pmap(quality_row, recordings(args.data))).sort_values("start")
    g = q.groupby("set", sort=False).agg(files=("num", "size"), samples=("samples", "median"),
        range_g=("range_g", lambda x: "/".join(map(str, sorted(set(x))))), dt_ms=("dt_ms", "median"),
        max_gap_ms=("max_gap_ms", "max"), lost=("lost", "sum"), acc_clip_pct=("acc_clip_pct", "mean"),
        gyro_clip_pct=("gyro_clip_pct", "mean"))
    show("Recordings in the order they were made (range should be 8 g)", g)
    for r in q[q.lost > 0].itertuples():
        print(f"{r.set} {r.num}: {r.lost} samples lost, longest gap {r.max_gap_ms:.0f} ms")
    print("Sensor range at each restart:")
    boot = q.uptime_s.diff().fillna(-1) < 0
    for r in q[boot].itertuples():
        print(f"  {pd.to_datetime(r.start, unit='s'):%Y-%m-%d %H:%M} UTC  first set {r.set:<20} +/- {r.range_g} g")


def still_mean(rec):
    d = read(rec[2])
    a, w = d[["ax", "ay", "az"]].to_numpy(), d[["gx", "gy", "gz"]].to_numpy()
    spread = [w[i:i + 200].std(0).max() + 100 * a[i:i + 200].std(0).max() for i in range(0, len(a) - 200, 50)]
    i = 50 * int(np.argmin(spread))
    return rec[0], rec[1], min(spread), a[i:i + 200].mean(0), w[i:i + 200].mean(0)


def cmd_calibrate(args):
    from scipy.optimize import least_squares
    recs = [r for r in recordings(args.data) if r[0].startswith(("Stationary", "LED_Map"))]
    poses = [p for p in pmap(still_mean, recs) if p[2] < 1.5]
    a = np.array([p[3] for p in poses])
    err = lambda x: np.linalg.norm((a - x[:3]) * x[3:], axis=1) - 1
    x = least_squares(err, [0, 0, 0, 1, 1, 1], loss="soft_l1", f_scale=0.005).x
    rms = lambda e: math.sqrt((e ** 2).mean())
    print(f"{len(poses)} still poses. |a| error {rms(np.linalg.norm(a, axis=1) - 1):.4f} g before, {rms(err(x)):.4f} g after")
    print("accelerometer offset (g):", x[:3].round(4), " scale:", x[3:].round(4))
    print("gyro offset (dps):", np.median([p[4] for p in poses], axis=0).round(3))
    led = {}
    for name, num, _, acc, _ in poses:
        if name.startswith("LED_Map"):
            v = (acc - x[:3]) * x[3:]
            led.setdefault(num, {})[name.split("/")[1]] = (v / np.linalg.norm(v), acc)
    rows = []
    for num, s in sorted(led.items()):
        u = np.array([v[0] for v in s.values()])
        mean = u.mean(0) / np.linalg.norm(u.mean(0))
        spread = np.degrees(np.arccos((u @ mean).clip(-1, 1))).max()
        raw = np.mean([s[k][1] for k in s if k != "LED_Map"], axis=0)  # pass LED_Map drifts, see the report
        rows.append((num, *raw.round(5), round(spread, 1)))
    t = pd.DataFrame(rows, columns=["LED", "ax", "ay", "az", "worst_spread_deg"])
    print(f"LED map: {len(t)} LEDs, passes disagree by {t.worst_spread_deg.median()} deg (median), {t.worst_spread_deg.max()} deg (worst)")
    if args.out:
        t.to_csv(args.out, index=False)
        print("wrote", args.out)


def cmd_train(args):
    from sklearn.metrics import roc_auc_score
    recs = load_all(args.data)
    cv, margins = cross_validate(recs)
    for k, (y, s) in margins.items():
        print(f"{k:<6} AUC {roc_auc_score(y, s):.4f}  finds {100 * (s[y == 1] > 0).mean():.1f}% of {(y == 1).sum()}"
              f"  false {100 * (s[y == 0] > 0).mean():.2f}% of {(y == 0).sum()}")
    show("Firmware at the time of recording", summarize([logged_result(r) for r in recs])[1])
    show(f"New detectors, cross-validated ({HOLDOUT} never trained on)", summarize(cv)[1])
    if args.dry_run:
        return
    write_header(fit_all(recs))
    print("\nwrote", HEADER)


def cmd_evaluate(args):
    if args.firmware:
        with tempfile.TemporaryDirectory() as tmp:
            exe = build_firmware(Path(tmp))
            res = pmap(replay, [(exe, r) for r in recordings(args.data)])
    else:
        res = run_all(load_all(args.data), read_header())
    t, g = summarize(res)
    show("Shipped parameters, scored on their own training data", g)
    if args.firmware:
        py = run_all(load_all(args.data), read_header())
        bad = [f"{a[0]} {a[1]}" for a, b in zip(res, py)
               if [e[1:] for e in a[3]] != [e[1:] for e in b[3]] or (a[4] != b[4]).any()
               or any(e[0] != f[0] for e, f in zip(a[3], b[3]))]
        print(f"\nC and Python agree on {len(res) - len(bad)} of {len(res)} recordings", bad or "")


INK, MUTED, GRID = "#191919", "#666666", "#e7e7e7"
BLUE, ORANGE, AQUA = "#257de0", "#f47230", "#00b894"


def style(ax, title, ylabel=None):
    ax.set_title(title, loc="left", fontsize=10, color=INK)
    ax.grid(True, color=GRID, lw=0.6)
    ax.set_axisbelow(True)
    ax.spines[:].set_visible(False)
    ax.tick_params(colors=MUTED, labelsize=8, length=0)
    if ylabel:
        ax.set_ylabel(ylabel, fontsize=8, color=MUTED)


def cmd_plot(args):
    import matplotlib.pyplot as plt
    path = Path(args.file).resolve()
    rec = (path.parent.name, 0, path)
    r, m = extract(rec), Motion(read(path))
    ev, st = detect(r, read_header())
    t = (m.ts - m.ts[0]) / 1e6
    fig, ax = plt.subplots(3, 1, figsize=(10, 7), sharex=True, layout="constrained")
    style(ax[0], f"{path.name}: jerk", "g per sample")
    ax[0].plot(t, m.jerk, color=BLUE, lw=1.5)
    style(ax[1], "Rotation about vertical (+ is counter-clockwise from above)", "dps")
    ax[1].plot(t, m.yaw, color=BLUE, lw=1.5)
    ax[1].fill_between(t, 0, 1, where=st != NONE, transform=ax[1].get_xaxis_transform(), color=AQUA, alpha=0.18, lw=0)
    style(ax[2], "Acceleration without gravity", "g")
    ax[2].plot(t, np.sqrt(m.lin2), color=BLUE, lw=1.5)
    ax[2].set_xlabel("seconds", fontsize=8, color=MUTED)
    for k, kind, hard in ev:
        ax[0].axvline(t[k], color=MUTED, lw=1, ls="--")
        ax[0].text(t[k], 0.95, " " + NAMES[kind] + (" (hard)" if hard else ""), transform=ax[0].get_xaxis_transform(),
                   fontsize=8, color=INK, va="top")
    print("events:", [(round(float(t[k]), 2), NAMES[kind]) for k, kind, _ in ev],
          " twist:", f"{100 * (st != NONE).mean():.0f}% of the time")
    if args.out:
        fig.savefig(args.out, dpi=150)
    else:
        plt.show()


def cmd_figures(args):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    out = Path(args.out or DATA / "Analysis")
    out.mkdir(parents=True, exist_ok=True)
    recs = load_all(args.data)

    # 1: what tells taps apart
    fig, axes = plt.subplots(1, 2, figsize=(10, 4.3), layout="constrained", sharey=True)
    taps = pd.concat([r["tap"].assign(set=r["set"], y=r["label"]["TAP"]) for r in recs])
    groups = [("Intentional taps", taps[taps.y == 1], BLUE, "o"),
              ("Table knock", taps[taps.set == "Table_Knock"], ORANGE, "s"),
              ("Set down", taps[taps.set == "Set_down"], AQUA, "^")]
    for ax, col, off, title in ((axes[0], "ln_gyro_peak", 5, "Knocks barely rotate the globe"),
                                (axes[1], "ln_gyro_before", 5, "Set-downs follow movement")):
        style(ax, title, "jerk peak (g per sample)" if ax is axes[0] else None)
        for name, g, c, mk in groups:
            ax.scatter((np.exp(g[col]) - off).clip(lower=0.1), np.exp(g.ln_jerk_peak) - 0.05, s=34, color=c,
                       marker=mk, ec="#ffffff", lw=0.8, label=name)
        ax.set_xscale("log")
        ax.set_yscale("log")
        ax.set_xticks([1, 10, 100], ["1", "10", "100"])
        ax.set_yticks([0.5, 1, 2, 4], ["0.5", "1", "2", "4"])
        ax.minorticks_off()
    axes[0].set_xlim(8, 450)
    axes[0].set_xlabel("gyro peak in the 60 ms after the spike (dps)", fontsize=8, color=MUTED)
    axes[1].set_xlabel("mean gyro in the 140 ms before the spike (dps)", fontsize=8, color=MUTED)
    axes[1].legend(fontsize=8, frameon=False, loc="lower left")
    fig.savefig(out / "tap_features.png", dpi=150)

    # 2: false taps, before and after (cross-validated)
    old = summarize([logged_result(r) for r in recs])[1]
    new = summarize(cross_validate(recs)[0])[1]
    sets = ["Table_Knock", "Set_down", "Squeeze", "Pick_Up", "Carrying_Pilot", "Curved_Translation", "Free_Rotate"]
    fig, axes = plt.subplots(1, 2, figsize=(10, 4), layout="constrained", sharey=True)
    y = np.arange(len(sets))[::-1]
    for ax, val, title in ((axes[0], lambda g: g.single + g.double, "False taps in the whole set (count)"),
                           (axes[1], lambda g: g.twist_pct, "Time reported as a twist (%)")):
        style(ax, title)
        ax.grid(False, axis="y")
        for g, c, dy, name in ((old, ORANGE, 0.19, "Firmware while recording"), (new, BLUE, -0.19, "New, cross-validated")):
            v = val(g).loc[sets].to_numpy(float)
            ax.barh(y + dy, v, height=0.34, color=c, label=name)
            for a, b in zip(y, v):
                ax.text(b, a + dy, f" {b:.0f}", va="center", fontsize=8, color=INK)
        ax.set_yticks(y, [s.replace("_", " ") for s in sets], color=INK)
    axes[0].legend(fontsize=8, frameon=False, loc="lower right")
    fig.savefig(out / "false_detections.png", dpi=150)

    # 3: one example of each yaw pattern
    fig, axes = plt.subplots(2, 2, figsize=(10, 5), layout="constrained", sharex=True, sharey=True)
    for ax, (name, num, title) in zip(axes.flat, (("Twist_Fast_CCW", 3, "Fast twist: strokes one way, with regrips"),
            ("Twist_Slow_CCW", 11, "Slow twist: steady, with hand ripple"),
            ("Curved_Translation", 9, "Curved translation: smooth, turns 150 degrees and back"),
            ("Free_Rotate", 5, "Free rotation: changes direction"))):
        m = Motion(read(DATA / name / f"{name}_{num}.csv"))
        style(ax, title, "yaw (dps)")
        ax.plot((m.ts - m.ts[0]) / 1e6, m.yaw, color=BLUE, lw=1.5)
    for ax in axes[1]:
        ax.set_xlabel("seconds", fontsize=8, color=MUTED)
    fig.savefig(out / "yaw_patterns.png", dpi=150)
    print("wrote figures to", out)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--data", type=Path, default=DATA, help="folder with the recordings")
    sub = p.add_subparsers(dest="cmd", required=True)
    sub.add_parser("quality")
    s = sub.add_parser("calibrate")
    s.add_argument("--out", help="write the LED map to this CSV")
    s = sub.add_parser("train")
    s.add_argument("--dry-run", action="store_true", help="only print scores")
    s = sub.add_parser("evaluate")
    s.add_argument("--firmware", action="store_true", help="run the C code and compare it with this script")
    s = sub.add_parser("plot")
    s.add_argument("file")
    s.add_argument("--out", help="save instead of showing")
    s = sub.add_parser("figures")
    s.add_argument("--out", help="output folder")
    args = p.parse_args()
    globals()[f"cmd_{args.cmd}"](args)


if __name__ == "__main__":
    main()
