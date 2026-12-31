#!/usr/bin/env python3
"""Run a RomanceDawn pattern on this computer and view it on a 3D globe.

    python sim/simulate.py --list
    python sim/simulate.py log_pose --motion "still 3, yaw 360 4, still 3" --open
    python sim/simulate.py fire --motion data/Active/Free_Rotate/Free_Rotate_1.csv

Needs a C compiler (gcc or clang). No Python packages. See sim/README.md.
"""
import argparse
import base64
import csv
import json
import math
import os
import random
import re
import shutil
import struct
import subprocess
import sys
import tempfile
import webbrowser
from pathlib import Path

SIM = Path(__file__).resolve().parent
ROOT = SIM.parent
MAIN_C = ROOT / "src" / "main.c"

# Every ESP header the firmware includes. Each one becomes esp_stub.h
STUB_HEADERS = """led_strip.h esp_log.h esp_timer.h esp_random.h ble.h
freertos/FreeRTOS.h freertos/task.h freertos/queue.h freertos/semphr.h
driver/i2c_master.h driver/i2c_slave.h driver/gpio.h""".split()
# Library code that talks to hardware, replaced by host.c
SKIP_DIRS = {"ble", "espressif__mpu6050"}
SKIP_FILES = {"gestures.c"}

# Measured from data/Active/Stationary
GYRO_BIAS = (-1.48, 0.57, -0.57)  # deg/s
GYRO_NOISE = 0.065
ACCE_NOISE = 0.003  # g
ACCE_LIMIT = 8.0  # g, ACC_SENS in gestures.c

# A real tap in 5 ms steps, from data/Active/Double_Tap_Pilot/Double_Tap_Pilot_14.csv (g)
TAP_STEP = 0.005
TAP = ((3.32, -0.10, 5.04), (-0.37, 1.13, -3.09), (1.05, 0.77, -0.21), (0.67, 0.51, 0.44), (0.02, 0.52, -0.75),
       (0.05, 0.23, 0.17), (-0.02, 0.10, 0.39), (-0.18, 0.01, 0.29), (-0.20, -0.05, 0.12), (-0.10, -0.02, 0.05))
TAP_GAP = 0.27  # seconds between the taps of a double tap

# grav_map.h was measured on the 60 LED globe. Two LEDs were added later, so on the globe every
# LED after them sits two places further along the strip. {strip index: position} of the new ones,
# from data/Active/LED_Map (LED 32 and 33, which count from 1)
ADDED_LEDS = {31: (0.53, 0.85, -0.02), 32: (0.19, 0.98, -0.02)}

MAX_VIEW_FRAMES = 15000  # longer runs are thinned out to keep the page light
IMPULSES = {"tap": "SINGLE TAP", "doubletap": "DOUBLE TAP", "shake": "SHAKE"}


# --- reading the firmware source ---

def define(text, name):
    m = re.search(rf"^\s*#define\s+{name}\s+(\d+)", text, re.M)
    if not m:
        sys.exit(f"could not find #define {name}")
    return int(m.group(1))


def pattern_names():
    """Names in the order a shake steps through them, from BuildAllPatterns()."""
    text = (ROOT / "lib/pattern/pattern.c").read_text(encoding="utf-8")
    header = (ROOT / "lib/pattern/pattern.h").read_text(encoding="utf-8")
    m = re.search(r"#if ENABLE_DEBUG_PATTERN(.*?)#else(.*?)#endif", text, re.S)
    block = m.group(1 if define(header, "ENABLE_DEBUG_PATTERN") else 2) if m else text
    names = [n for _, n in sorted((int(i), n) for i, n in re.findall(r"\barr\[(\d+)\]\s*=\s*(\w+)\s*;", block))]
    if not names:
        sys.exit("could not find the pattern list in BuildAllPatterns(), lib/pattern/pattern.c")
    return names


def led_positions():
    """Where each LED really is on the globe, which is not always where the firmware thinks it is."""
    src = (ROOT / "lib/pattern/grav_map.h").read_text(encoding="utf-8")
    count = define((ROOT / "lib/led_control/led_control.h").read_text(encoding="utf-8"), "MAX_LED")
    num = r"\s*(-?[\d.]+)f?\s*"
    leds = [tuple(map(float, m)) for m in re.findall(rf"\{{{num},{num},{num}\}}", src)]
    if len(leds) != count:
        print(f"WARNING: LED_GRAVITY has {len(leds)} positions for {count} LEDs, so patterns that use "
              "positions light the wrong LEDs. The page shows the LEDs where they are on the globe")
        if len(leds) + len(ADDED_LEDS) == count:
            for idx, pos in sorted(ADDED_LEDS.items()):
                leds.insert(idx, pos)
        else:
            sys.exit("the simulator does not know where the other LEDs are. Update LED_GRAVITY in grav_map.h")
    return [unit(v) for v in leds]


# --- vectors and quaternions (w, x, y, z). A quaternion turns globe axes into room axes ---

def unit(v):
    m = math.sqrt(sum(x * x for x in v))
    return tuple(x / m for x in v)


def qmul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw * bw - ax * bx - ay * by - az * bz, aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw)


def qconj(q):
    return (q[0], -q[1], -q[2], -q[3])


def qrot(q, v):
    return qmul(qmul(q, (0.0, *v)), qconj(q))[1:]


def qaxis(axis, deg):
    h = math.radians(deg) / 2
    return (math.cos(h), *(math.sin(h) * x for x in axis))


def qbetween(a, b):
    """Shortest rotation taking unit vector a to unit vector b."""
    d = sum(x * y for x, y in zip(a, b))
    if d < -0.9999:
        return qaxis(unit((0.0, -a[2], a[1]) if abs(a[0]) < 0.7 else (-a[1], a[0], 0.0)), 180)
    return unit((1 + d, a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]))


def nlerp(a, b, t):
    s = 1 if sum(x * y for x, y in zip(a, b)) >= 0 else -1
    return unit(tuple(x + t * (s * y - x) for x, y in zip(a, b)))


# --- motion. Both sources return samples [(t_us, acce, gyro)], quats and expected gestures ---

UP = (0.0, 0.0, 1.0)
AXES = {"yaw": (0.0, 0.0, 1.0), "pitch": (1.0, 0.0, 0.0), "roll": (0.0, 1.0, 0.0)}


def parse_steps(text):
    steps = []
    for raw in re.split(r"[,\n]", text):
        words = raw.split()
        if not words:
            continue
        name = words[0].lower()
        try:
            args = [float(w) for w in words[1:]]
        except ValueError:
            sys.exit(f"motion step '{raw.strip()}': expected numbers after '{name}'")
        if name == "still" and len(args) == 1:
            steps.append((name, 0.0, args[0]))
        elif name in AXES and len(args) in (1, 2):
            steps.append((name, args[0], args[1] if len(args) == 2 else abs(args[0]) / 90))
        elif name in ("tap", "doubletap") and not args:
            steps.append((name, 0.0, 1.0 if name == "tap" else 1.3))  # long enough to be reported
        elif name == "shake" and len(args) <= 1:
            steps.append((name, 0.0, args[0] if args else 1.0))
            steps.append(("still", 0.0, 1.0))
        else:
            sys.exit(f"unknown motion step '{raw.strip()}'. Use: still S | yaw/pitch/roll DEG [S] | "
                     "tap | doubletap | shake [S]")
        if steps[-1][2] <= 0:
            sys.exit(f"motion step '{raw.strip()}' needs a duration above 0")
    if not steps:
        sys.exit("the motion is empty")
    return steps


def scripted_motion(text, dt, up, ideal, rng):
    q = qbetween(up, UP)
    bias = (0, 0, 0) if ideal else GYRO_BIAS
    gn, an = (0, 0) if ideal else (GYRO_NOISE, ACCE_NOISE)
    samples, quats, expected = [], [], []
    n = 0
    for name, deg, secs in parse_steps(text):
        count = max(1, round(secs / dt))
        start, last = q, 0.0
        if name in IMPULSES:
            expected.append((n * dt, (n + count) * dt + 1.0, name))
        for i in range(1, count + 1):
            omega = (0.0, 0.0, 0.0)
            push = [0.0, 0.0, 0.0]  # hand acceleration, room axes (g)
            if name in AXES:
                u = i / count
                angle = deg * u * u * (3 - 2 * u)  # ease in and out
                omega = tuple(a * (angle - last) / dt for a in AXES[name])
                q, last = qmul(qaxis(AXES[name], angle), start), angle
            elif name == "shake":
                push[0] = 6.0 * math.sin(2 * math.pi * 6 * i * dt)  # as violent as data/Active/Twist_Shake_Hard
            elif name in ("tap", "doubletap"):
                for hit in (0.1, 0.1 + TAP_GAP) if name == "doubletap" else (0.1,):
                    k = math.floor((i * dt - hit) / TAP_STEP + 0.5)
                    if 0 <= k < len(TAP):
                        push = list(TAP[k])
            back = qconj(q)
            acce = qrot(back, (push[0], push[1], 1.0 + push[2]))
            gyro = qrot(back, omega)
            samples.append((round(n * dt * 1e6), tuple(max(-ACCE_LIMIT, min(ACCE_LIMIT, a + rng.gauss(0, an))) for a in acce),
                            tuple(g + b + rng.gauss(0, gn) for g, b in zip(gyro, bias))))
            quats.append(q)
            n += 1
    return samples, quats, expected


def recorded_motion(path):
    samples = []
    with open(path, newline="") as f:
        for row in csv.DictReader(f):
            try:
                samples.append((int(row["ts"]), tuple(float(row[k]) for k in ("ax", "ay", "az")),
                                tuple(float(row[k]) for k in ("gx", "gy", "gz"))))
            except (KeyError, TypeError, ValueError):
                sys.exit(f"{path}: expected columns ts, ax, ay, az, gx, gy, gz")
    if len(samples) < 2:
        sys.exit(f"{path}: not enough samples")
    samples.sort(key=lambda s: s[0])
    t0 = samples[0][0]
    samples = [(t - t0, a, g) for t, a, g in samples]
    # The true orientation is unknown, so estimate it: follow the gyro, lean toward gravity
    q = qbetween(unit(samples[0][1]), UP)
    quats = [q]
    for (tp, _, _), (t, a, g) in zip(samples, samples[1:]):
        dt = min((t - tp) / 1e6, 0.1)
        speed = math.sqrt(sum(x * x for x in g))
        if speed > 1e-6:
            q = qmul(q, qaxis(tuple(x / speed for x in g), speed * dt))
        amag = math.sqrt(sum(x * x for x in a))
        if abs(amag - 1) < 0.15:
            level = qmul(qbetween(unit(qrot(q, a)), UP), q)
            q = nlerp(q, level, min(2 * dt, 1))
        q = unit(q)
        quats.append(q)
    return samples, quats, []


# --- compile and run ---

def build(work, sanitize):
    stubs = work / "stubs"
    for h in STUB_HEADERS:
        f = stubs / h
        f.parent.mkdir(parents=True, exist_ok=True)
        f.write_text('#include "esp_stub.h"\n')
    cc = os.environ.get("CC") or next((c for c in ("cc", "gcc", "clang") if shutil.which(c)), None)
    if not cc:
        sys.exit("no C compiler found. Install gcc or clang, or set CC")
    libs = [d for d in sorted((ROOT / "lib").iterdir()) if d.is_dir()]
    sources = [str(f) for d in libs if d.name not in SKIP_DIRS
               for f in sorted(d.glob("*.c")) if f.name not in SKIP_FILES]
    includes = [stubs, SIM] + [d for d in libs if d.name not in SKIP_DIRS] + \
               [ROOT / "lib/espressif__mpu6050/include"]
    exe = work / ("host.exe" if os.name == "nt" else "host")
    cmd = [cc, "-std=gnu17", "-O1", "-g", "-w", "-o", str(exe), str(SIM / "host.c"), *sources]
    for i in includes:
        cmd += ["-I", str(i)]
    checks = ["-fsanitize=address,undefined", "-fno-omit-frame-pointer"]
    if sanitize:
        r = subprocess.run(cmd + checks + ["-lm"], capture_output=True, text=True)
        if r.returncode == 0:
            return exe
    r = subprocess.run(cmd + ["-lm"], capture_output=True, text=True)
    if r.returncode:
        sys.exit(f"{r.stderr}\nThe firmware did not compile. If an ESP header or function is missing, "
                 "add it to STUB_HEADERS in simulate.py or to esp_stub.h")
    if sanitize:
        print("note: this compiler has no sanitizers, so memory errors will not be reported")
    return exe


def run_host(work, exe, samples, seed, shakes, log):
    motion, out = work / "motion.txt", work / "frames.bin"
    motion.write_text("".join(
        f"{t} {a[0]:.6f} {a[1]:.6f} {a[2]:.6f} {g[0]:.5f} {g[1]:.5f} {g[2]:.5f}\n" for t, a, g in samples))
    env = dict(os.environ, ASAN_OPTIONS="detect_leaks=0")
    r = subprocess.run([str(exe), str(motion), str(out), str(seed), str(shakes), str(int(log))],
                       stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, env=env)
    if r.stderr:
        print(r.stderr, end="", file=sys.stderr)
    if r.returncode:
        sys.exit(f"the simulation crashed (exit code {r.returncode})")
    if "runtime error" in r.stderr:
        print("WARNING: the firmware did something undefined, see 'runtime error' above")
    events = [(int(t) / 1e6, name) for t, name in (l.split(" ", 1) for l in r.stdout.splitlines())]
    return out.read_bytes(), events


# --- output ---

def write_page(path, title, motion_label, data, leds, samples, quats, events, frame_dt):
    size = 8 + 3 * len(leds)
    total = len(data) // size
    if total == 0:
        sys.exit("the simulation produced no frames")
    every = max(1, math.ceil(total / MAX_VIEW_FRAMES))
    colors, turns = bytearray(), bytearray()
    j = 0
    for i in range(0, total, every):
        t = struct.unpack_from("=q", data, i * size)[0]
        colors += data[i * size + 8:(i + 1) * size]
        while j + 1 < len(samples) and samples[j + 1][0] <= t:
            j += 1
        q = quats[j]
        if j + 1 < len(samples):
            span = samples[j + 1][0] - samples[j][0]
            q = nlerp(q, quats[j + 1], (t - samples[j][0]) / span) if span > 0 else q
        turns += struct.pack("<4h", *(round(x * 32767) for x in q))
    payload = {"title": title, "motion": motion_label, "dt": frame_dt * every, "leds": leds,
               "events": [[round(t, 3), n] for t, n in events],
               "colors": base64.b64encode(colors).decode(), "turns": base64.b64encode(turns).decode()}
    text = json.dumps(payload).replace("<", "\\u003c")
    page = (SIM / "viewer.html").read_text(encoding="utf-8")
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(page.replace("/*SIM_DATA*/null", text), encoding="utf-8")
    return total


def main():
    main_src = MAIN_C.read_text(encoding="utf-8")
    names = pattern_names()
    ap = argparse.ArgumentParser(description="Simulate a RomanceDawn pattern and view it on a 3D globe.")
    ap.add_argument("pattern", nargs="?", help="pattern name, see --list")
    ap.add_argument("--list", action="store_true", help="list the patterns in the firmware")
    ap.add_argument("--motion", default="still 2, yaw 180 3, pitch 60 2, still 1, pitch -60 2, still 2",
                    help="steps like 'still 2, yaw 360 4, tap', or a recording (.csv)")
    ap.add_argument("--up", default="0,0,1", help="globe axis facing up at the start of a scripted motion")
    ap.add_argument("--ideal", action="store_true", help="scripted motion without sensor noise and gyro bias")
    ap.add_argument("--seed", type=int, default=1, help="random seed, same seed gives the same run")
    ap.add_argument("--out", type=Path, help="output page (default sim/out/PATTERN.html)")
    ap.add_argument("--open", action="store_true", help="open the page in the browser")
    ap.add_argument("--log", action="store_true", help="show the firmware's ESP_LOG output")
    ap.add_argument("--no-checks", action="store_true", help="build without memory checks")
    args = ap.parse_args()
    if args.list:
        print("\n".join(names))
        return
    if args.pattern not in names:
        ap.error(f"choose a pattern: {', '.join(names)}")

    tick = define(main_src, "SCHED_INTV") / 1000
    if args.motion.lower().endswith(".csv"):
        samples, quats, expected = recorded_motion(args.motion)
        label = Path(args.motion).name
    else:
        try:
            up = tuple(float(x) for x in args.up.split(","))
            assert len(up) == 3 and any(up)
        except (ValueError, AssertionError):
            ap.error("--up needs three numbers, like 0,0,1")
        samples, quats, expected = scripted_motion(
            args.motion, tick * define(main_src, "MPU_REF"), unit(up), args.ideal, random.Random(args.seed))
        label = " ".join(args.motion.split())

    with tempfile.TemporaryDirectory() as tmp:
        exe = build(Path(tmp), not args.no_checks)
        leds = led_positions()
        data, events = run_host(Path(tmp), exe, samples, args.seed, names.index(args.pattern), args.log)
    for t, name in events:
        print(f"{t:8.2f}s  {name}" + ("  (switches pattern unless locked)" if name == "SHAKE" else ""))
    for t0, t1, step in expected:
        if not any(t0 <= t <= t1 and n == IMPULSES[step] for t, n in events):
            print(f"WARNING: the firmware did not detect the {step} at {t0:.2f}s")

    out = args.out or SIM / "out" / f"{args.pattern}.html"
    total = write_page(out, args.pattern, label, data, leds, samples, quats, events,
                       tick * define(main_src, "LED_REF"))
    print(f"{total} frames ({samples[-1][0] / 1e6:.1f}s) -> {out}")
    if args.open:
        webbrowser.open(out.resolve().as_uri())


if __name__ == "__main__":
    main()
