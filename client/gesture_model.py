#!/usr/bin/env python3
"""
Reference (bit-for-bit intent) model of the on-device gesture detectors.

This module is a line-by-line mirror of the C library in lib/gesture_detect/.
Every class here corresponds to one C module and every constant in PARAMS
corresponds to a #define in gesture_config.h.  Keep the two in sync: the
offline analysis script (gesture_analysis.py) uses this model to evaluate
detection performance on recorded data, and test/host/gesture_replay.c runs
the C code on the same CSV files so the two can be diffed.

Signal chain per 30 ms sample (33.3 Hz):

    raw accel/gyro -> calibration -> front end (|a|, |w|, jerk, gravity
    estimate, twist rate, rest detector, steady detector, tap impulse
    detector, shake peak detector) -> per-gesture state machines -> engine
    arbitration -> events
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

# --------------------------------------------------------------------------
# Parameters (mirror of gesture_config.h).  Units: g, deg/s, samples @30 ms.
# --------------------------------------------------------------------------
PARAMS = dict(
    # Calibration (6-position ellipsoid fit on Stationary_* data, see report)
    ACC_OFF=(0.0371, -0.0176, -0.0676),     # g
    ACC_SCALE=(0.9991, 0.9962, 1.0197),     # unitless
    GYRO_BIAS=(-1.336, 0.585, -0.484),      # deg/s
    BIAS_ONLINE_K=0.02,                     # EMA gain for gyro-bias update while at rest (0 = off)

    DT_NOM=0.030,                           # s

    # Gravity estimator (complementary filter)
    GRAV_K=0.05,                            # accel correction gain per sample
    GRAV_ACC_TOL=0.20,                      # use accel only if ||a|-1| < tol (g)

    # Rest (on a surface) detector: bias-independent gyro/accel std over window
    REST_N=15,                              # samples (0.45 s)
    REST_GYRO_STD=0.25,                     # deg/s  (stationary <= 0.23, handheld >= 0.27)
    REST_ACC_STD=0.015,                     # g     (stationary <= 0.010)

    # Steady (held still, any orientation) detector used by flip detectors
    STEADY_N=8,                             # samples (0.24 s)
    STEADY_W=30.0,                          # deg/s
    STEADY_ACC_TOL=0.10,                    # g

    # Tap impulse detector (learned with a decision tree, see analysis)
    TAP_J_MIN=0.30,                         # g, jerk peak |a[n]-a[n-1]|
    TAP_PRE_W_MAX=50.0,                     # deg/s, mean |w| over [p-10, p-2]
    TAP_POST_W_MAX=65.0,                    # deg/s, mean |w| over [p+2, p+5]
    TAP_CTX_N=30,                           # samples of |a| history before the peak (0.9 s)
    TAP_PRE_ASTD_MAX=0.08,                  # g, std of |a| over [p-31, p-2] (taps <= 0.05, walking >= 0.13)
    TAP_PRE_START=10, TAP_PRE_END=2,
    TAP_POST_START=2, TAP_POST_END=5,
    TAP_REFRACT=5,                          # samples: merge ringing / hand recoil within 0.15 s
    TAP_PUSH_A1=0.30,                       # g: weak impulse (jerk < PUSH_J) followed by |a|[p+1]-1 >= A1
    TAP_PUSH_A2=0.20,                       #    and |a|[p+2]-1 >= A2 is a sustained push (lift), not a tap
    TAP_PUSH_J=0.60,
    TAP_ISO_PRE=20,                         # samples: no other impulse 0.6 s before 1st tap
    SINGLE_WAIT=20,                         # samples: 0.6 s with no 2nd impulse -> single tap
    DOUBLE_DT_MIN=5,                        # samples (0.15 s)
    DOUBLE_DT_MAX=20,                       # samples (0.60 s)
    DOUBLE_GUARD=12,                        # samples: no 3rd impulse for 0.36 s after 2nd tap

    # Shake
    SHAKE_J=1.5,                            # g, large jerk peak
    SHAKE_REFRACT=2,                        # samples between counted peaks
    SHAKE_WIN=33,                           # samples (1.0 s)
    SHAKE_COUNT=4,                          # peaks inside window
    SHAKE_CALM_W=60.0,                      # deg/s, calm condition to end lockout
    SHAKE_CALM_J=0.5,                       # g
    SHAKE_CALM_N=15,                        # samples (0.45 s) of calm to end lockout

    # Orientation-change gestures (flip over / quarter flip)
    MOVE_W=60.0,                            # deg/s, start of a movement
    MOVE_MAX_N=83,                          # samples (2.5 s) max movement duration
    FLIP_MIN_ANGLE=140.0,                   # deg
    FLIP_MIN_PEAK_W=150.0,                  # deg/s
    QFLIP_MIN_ANGLE=65.0,                   # deg
    QFLIP_MAX_ANGLE=125.0,                  # deg
    QFLIP_MIN_PEAK_W=180.0,                 # deg/s

    # Liftoff
    LIFT_DV=0.15,                           # g above 1 g along the rest "up" axis
    LIFT_WIN=27,                            # samples (0.8 s) after rest ends to see the push
    LIFT_CONFIRM=15,                        # samples (0.45 s) without returning to rest

    # Twist (yaw about gravity)
    TW_ON=40.0,                             # deg/s, |w . g| to be inside a stroke
    TW_ANGLE=60.0,                          # deg, stroke angle to report
    TW_PEAK=170.0,                          # deg/s, stroke peak rate (rejects body turns while walking)
    TW_FRAC=0.60,                           # fraction of rotation energy about gravity
)

EV_NONE, EV_SINGLE_TAP, EV_DOUBLE_TAP, EV_SHAKE, EV_FLIP, EV_QFLIP, EV_LIFTOFF, EV_TWIST_CW, EV_TWIST_CCW = range(9)
EVENT_NAMES = {EV_SINGLE_TAP: "SINGLE_TAP", EV_DOUBLE_TAP: "DOUBLE_TAP", EV_SHAKE: "SHAKE",
               EV_FLIP: "FLIP_OVER", EV_QFLIP: "QUARTER_FLIP", EV_LIFTOFF: "LIFTOFF",
               EV_TWIST_CW: "TWIST_CW", EV_TWIST_CCW: "TWIST_CCW"}

HIST = 64  # history ring length (power of two in C)


def _norm(v):
    return math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _unit(v):
    n = _norm(v)
    return (v[0] / n, v[1] / n, v[2] / n) if n > 1e-6 else (0.0, 0.0, 1.0)


def _angle_deg(u, v):
    c = max(-1.0, min(1.0, _dot(_unit(u), _unit(v))))
    return math.degrees(math.acos(c))


# --------------------------------------------------------------------------
# Front end  (gesture_common.c)
# --------------------------------------------------------------------------
@dataclass
class Impulse:
    p: int          # sample index of the jerk peak
    valid: bool     # impulse looks like a tap: calm gyro after it, not a sustained push
    quiet: bool     # and calm gyro / |a| before it (required for a first tap)
    jpk: float


@dataclass
class Frame:
    n: int = 0
    dt: float = 0.03
    a: tuple = (0.0, 0.0, 1.0)
    w: tuple = (0.0, 0.0, 0.0)
    amag: float = 1.0
    wmag: float = 0.0
    jerk: float = 0.0
    g: tuple = (0.0, 0.0, 1.0)     # gravity unit vector estimate (sensor frame, "up" reading)
    twist: float = 0.0             # deg/s about gravity (+ = CCW looking down the +g axis)
    rest: bool = False
    rest_g: tuple = (0.0, 0.0, 1.0)
    steady: bool = False
    steady_g: tuple = (0.0, 0.0, 1.0)
    impulse: Impulse | None = None
    shake_peaks: int = 0


class FrontEnd:
    def __init__(self, P=PARAMS):
        self.P = P
        self.n = -1
        self.bias = list(P["GYRO_BIAS"])
        self.a_prev = None
        self.g = None
        self.h_j = [0.0] * HIST
        self.h_w = [0.0] * HIST
        self.h_a = [(0.0, 0.0, 0.0)] * HIST
        self.h_am = [1.0] * HIST
        self.h_gy = [(0.0, 0.0, 0.0)] * HIST
        self.steady_cnt = 0
        self.last_cand = -10_000
        self.last_shake_pk = -10_000
        self.shake_times = []
        self.last_ts = None

    def _h(self, buf, k):
        return buf[k % HIST]

    def update(self, ts_us, ax, ay, az, gx, gy, gz) -> Frame:
        P = self.P
        self.n += 1
        n = self.n
        f = Frame(n=n)
        # dt from device timestamp (robust to jitter / drops)
        if self.last_ts is None:
            dt = P["DT_NOM"]
        else:
            dt = (ts_us - self.last_ts) * 1e-6
            if dt <= 0.0 or dt > 0.2:
                dt = P["DT_NOM"]
        self.last_ts = ts_us
        f.dt = dt
        # calibration
        o, s = P["ACC_OFF"], P["ACC_SCALE"]
        a = ((ax - o[0]) / s[0], (ay - o[1]) / s[1], (az - o[2]) / s[2])
        graw = (gx, gy, gz)
        w = (gx - self.bias[0], gy - self.bias[1], gz - self.bias[2])
        f.a, f.w = a, w
        f.amag, f.wmag = _norm(a), _norm(w)
        f.jerk = 0.0 if self.a_prev is None else _norm((a[0] - self.a_prev[0], a[1] - self.a_prev[1], a[2] - self.a_prev[2]))
        self.a_prev = a
        k = n % HIST
        self.h_j[k], self.h_w[k], self.h_a[k], self.h_gy[k], self.h_am[k] = f.jerk, f.wmag, a, graw, f.amag

        # gravity estimate: propagate with gyro, correct with accel
        if self.g is None:
            self.g = _unit(a)
        else:
            r = (math.radians(w[0]) * dt, math.radians(w[1]) * dt, math.radians(w[2]) * dt)
            g = self.g
            # body-frame gravity rotates opposite to the body: dg = -w x g
            cx = r[1] * g[2] - r[2] * g[1]
            cy = r[2] * g[0] - r[0] * g[2]
            cz = r[0] * g[1] - r[1] * g[0]
            g = _unit((g[0] - cx, g[1] - cy, g[2] - cz))
            if abs(f.amag - 1.0) < P["GRAV_ACC_TOL"]:
                kk = P["GRAV_K"]
                au = (a[0] / f.amag, a[1] / f.amag, a[2] / f.amag)
                g = _unit(((1 - kk) * g[0] + kk * au[0], (1 - kk) * g[1] + kk * au[1], (1 - kk) * g[2] + kk * au[2]))
            self.g = g
        f.g = self.g
        f.twist = _dot(w, self.g)

        # rest detector (std over REST_N samples; uses raw gyro so bias-free)
        N = P["REST_N"]
        if n >= N - 1:
            sg = [0.0, 0.0, 0.0]; sg2 = [0.0, 0.0, 0.0]; sa = [0.0, 0.0, 0.0]; sa2 = [0.0, 0.0, 0.0]
            for i in range(n - N + 1, n + 1):
                gv = self._h(self.h_gy, i); av = self._h(self.h_a, i)
                for c in range(3):
                    sg[c] += gv[c]; sg2[c] += gv[c] * gv[c]
                    sa[c] += av[c]; sa2[c] += av[c] * av[c]
            gvar = sum(max(0.0, sg2[c] / N - (sg[c] / N) ** 2) for c in range(3))
            avar = sum(max(0.0, sa2[c] / N - (sa[c] / N) ** 2) for c in range(3))
            f.rest = math.sqrt(gvar) < P["REST_GYRO_STD"] and math.sqrt(avar) < P["REST_ACC_STD"]
            if f.rest:
                f.rest_g = _unit((sa[0] / N, sa[1] / N, sa[2] / N))
                kb = P["BIAS_ONLINE_K"]
                if kb > 0.0:
                    for c in range(3):
                        self.bias[c] += kb * (sg[c] / N - self.bias[c])

        # steady detector (handheld still, any orientation)
        if f.wmag < P["STEADY_W"] and abs(f.amag - 1.0) < P["STEADY_ACC_TOL"]:
            self.steady_cnt += 1
        else:
            self.steady_cnt = 0
        M = P["STEADY_N"]
        if self.steady_cnt >= M:
            f.steady = True
            sx = sy = sz = 0.0
            for i in range(n - M + 1, n + 1):
                av = self._h(self.h_a, i)
                sx += av[0]; sy += av[1]; sz += av[2]
            f.steady_g = _unit((sx, sy, sz))

        # tap impulse detector: evaluate peak p = n - POST_END (all context known)
        p = n - P["TAP_POST_END"]
        if p - P["TAP_PRE_START"] >= 0:
            jp = self._h(self.h_j, p)
            if (jp >= P["TAP_J_MIN"] and jp >= self._h(self.h_j, p - 1) and jp > self._h(self.h_j, p + 1)
                    and p - self.last_cand >= P["TAP_REFRACT"]):
                self.last_cand = p
                pre = [self._h(self.h_w, i) for i in range(p - P["TAP_PRE_START"], p - P["TAP_PRE_END"] + 1)]
                post = [self._h(self.h_w, i) for i in range(p + P["TAP_POST_START"], p + P["TAP_POST_END"] + 1)]
                pre_w = sum(pre) / len(pre)
                post_w = sum(post) / len(post)
                # |a| variability over the preceding ~0.9 s (walking / handling context)
                lo = max(0, p - P["TAP_PRE_END"] - P["TAP_CTX_N"] + 1)
                hi = p - P["TAP_PRE_END"]
                m = hi - lo + 1
                s1 = s2 = 0.0
                for i in range(lo, hi + 1):
                    v = self._h(self.h_am, i)
                    s1 += v; s2 += v * v
                astd = math.sqrt(max(0.0, s2 / m - (s1 / m) ** 2))
                push = (jp < P["TAP_PUSH_J"]
                        and self._h(self.h_am, p + 1) - 1.0 >= P["TAP_PUSH_A1"]
                        and self._h(self.h_am, p + 2) - 1.0 >= P["TAP_PUSH_A2"])
                valid = post_w <= P["TAP_POST_W_MAX"] and not push
                quiet = valid and pre_w <= P["TAP_PRE_W_MAX"] and astd <= P["TAP_PRE_ASTD_MAX"]
                f.impulse = Impulse(p, valid, quiet, jp)

        # shake peak detector: local max of jerk at n-1
        q = n - 1
        if q >= 1:
            jq = self._h(self.h_j, q)
            if (jq >= P["SHAKE_J"] and jq >= self._h(self.h_j, q - 1) and jq > f.jerk
                    and q - self.last_shake_pk >= P["SHAKE_REFRACT"]):
                self.last_shake_pk = q
                self.shake_times.append(q)
        self.shake_times = [t for t in self.shake_times if n - t < P["SHAKE_WIN"]]
        f.shake_peaks = len(self.shake_times)
        return f


# --------------------------------------------------------------------------
# Gesture state machines  (one class per C module)
# --------------------------------------------------------------------------
class SingleTap:
    """gesture_single_tap.c"""
    def __init__(self, P=PARAMS):
        self.P = P; self.reset(); self.last_imp = -10_000

    def reset(self):
        self.pending = None

    def update(self, f: Frame) -> int:
        P = self.P
        ev = EV_NONE
        imp = f.impulse
        if imp is not None:
            if self.pending is not None:
                self.pending = None                    # second impulse: not a single tap
            elif imp.quiet and imp.p - self.last_imp >= P["TAP_ISO_PRE"]:
                self.pending = imp.p
            self.last_imp = imp.p
        # emit once every impulse that could fall in the window has been evaluated
        if self.pending is not None and f.n - P["TAP_POST_END"] >= self.pending + P["SINGLE_WAIT"]:
            ev = EV_SINGLE_TAP
            self.pending = None
        return ev


class DoubleTap:
    """gesture_double_tap.c"""
    IDLE, FIRST, SECOND = 0, 1, 2

    def __init__(self, P=PARAMS):
        self.P = P; self.reset(); self.last_imp = -10_000

    def reset(self):
        self.state = self.IDLE; self.t1 = 0; self.t2 = 0

    def update(self, f: Frame) -> int:
        P = self.P
        ev = EV_NONE
        imp = f.impulse
        horizon = f.n - P["TAP_POST_END"]        # latest sample whose impulse status is known
        if imp is not None:
            iso = imp.p - self.last_imp >= P["TAP_ISO_PRE"]
            if self.state == self.IDLE:
                if imp.quiet and iso:
                    self.state, self.t1 = self.FIRST, imp.p
            elif self.state == self.FIRST:
                dtp = imp.p - self.t1
                if imp.valid and P["DOUBLE_DT_MIN"] <= dtp <= P["DOUBLE_DT_MAX"]:
                    self.state, self.t2 = self.SECOND, imp.p
                else:
                    self.state = self.IDLE
            elif self.state == self.SECOND:
                self.state = self.IDLE                 # third impulse -> not a double tap
            self.last_imp = imp.p
        if self.state == self.FIRST and horizon > self.t1 + P["DOUBLE_DT_MAX"]:
            self.state = self.IDLE
        if self.state == self.SECOND and horizon >= self.t2 + P["DOUBLE_GUARD"]:
            self.state = self.IDLE
            ev = EV_DOUBLE_TAP
        return ev


class Shake:
    """gesture_shake.c"""
    def __init__(self, P=PARAMS):
        self.P = P; self.active = False; self.calm = 0

    def update(self, f: Frame) -> int:
        P = self.P
        if not self.active:
            if f.shake_peaks >= P["SHAKE_COUNT"]:
                self.active, self.calm = True, 0
                return EV_SHAKE
            return EV_NONE
        if f.wmag < P["SHAKE_CALM_W"] and f.jerk < P["SHAKE_CALM_J"]:
            self.calm += 1
            if self.calm >= P["SHAKE_CALM_N"]:
                self.active = False
        else:
            self.calm = 0
        return EV_NONE


class _OrientationChange:
    """Shared logic of flip / quarter flip: steady -> move -> steady."""
    SEEK, REF, MOVING = 0, 1, 2

    def __init__(self, P=PARAMS):
        self.P = P; self.reset()

    def reset(self):
        self.state = self.SEEK; self.ref = None; self.start = 0; self.peak = 0.0

    def step(self, f: Frame):
        """Returns (angle, peak_w) when a movement finishes, else None."""
        P = self.P
        out = None
        if self.state == self.SEEK:
            if f.steady:
                self.ref, self.state = f.steady_g, self.REF
        elif self.state == self.REF:
            if f.steady:
                self.ref = f.steady_g
            elif f.wmag >= P["MOVE_W"]:
                self.state, self.start, self.peak = self.MOVING, f.n, f.wmag
        elif self.state == self.MOVING:
            self.peak = max(self.peak, f.wmag)
            if f.steady:
                out = (_angle_deg(self.ref, f.steady_g), self.peak)
                self.ref, self.state = f.steady_g, self.REF
            elif f.n - self.start > P["MOVE_MAX_N"]:
                self.state = self.SEEK                # too long: not a gesture
        return out


class FlipOver(_OrientationChange):
    """gesture_flip_over.c"""
    def update(self, f: Frame) -> int:
        r = self.step(f)
        if r and r[0] >= self.P["FLIP_MIN_ANGLE"] and r[1] >= self.P["FLIP_MIN_PEAK_W"]:
            return EV_FLIP
        return EV_NONE


class QuarterFlip(_OrientationChange):
    """gesture_quarter_flip.c"""
    def update(self, f: Frame) -> int:
        r = self.step(f)
        P = self.P
        if r and P["QFLIP_MIN_ANGLE"] <= r[0] <= P["QFLIP_MAX_ANGLE"] and r[1] >= P["QFLIP_MIN_PEAK_W"]:
            return EV_QFLIP
        return EV_NONE


class Liftoff:
    """gesture_liftoff.c"""
    WAIT_REST, REST, LIFTING, CONFIRM, MOVED = 0, 1, 2, 3, 4

    def __init__(self, P=PARAMS):
        self.P = P; self.reset()

    def reset(self):
        self.state = self.WAIT_REST; self.up = (0.0, 0.0, 1.0); self.t0 = 0

    def update(self, f: Frame) -> int:
        P = self.P
        if self.state in (self.WAIT_REST, self.MOVED):
            if f.rest:
                self.state, self.up = self.REST, f.rest_g
        elif self.state == self.REST:
            if f.rest:
                self.up = f.rest_g
            else:
                self.state, self.t0 = self.LIFTING, f.n
        if self.state == self.LIFTING:
            if f.rest:
                self.state = self.REST
            elif _dot(f.a, self.up) >= 1.0 + P["LIFT_DV"]:
                self.state, self.t0 = self.CONFIRM, f.n
            elif f.n - self.t0 > P["LIFT_WIN"]:
                self.state = self.MOVED
        elif self.state == self.CONFIRM:
            if f.rest:
                self.state = self.REST                # bump: back on the table
            elif f.n - self.t0 >= P["LIFT_CONFIRM"]:
                self.state = self.MOVED
                return EV_LIFTOFF
        return EV_NONE


class Twist:
    """gesture_twist.c  (also exposes a continuous twist angle for UI use)"""
    def __init__(self, P=PARAMS):
        self.P = P; self.reset(); self.angle_total = 0.0

    def reset(self):
        self.sign = 0; self.angle = 0.0; self.peak = 0.0; self.e_tw = 0.0; self.e_w = 0.0; self.fired = False

    def update(self, f: Frame) -> int:
        P = self.P
        tw = f.twist
        self.angle_total += tw * f.dt
        s = 1 if tw >= P["TW_ON"] else (-1 if tw <= -P["TW_ON"] else 0)
        if s == 0 or s != self.sign:
            self.reset()
            if s == 0:
                return EV_NONE
            self.sign = s
        self.angle += abs(tw) * f.dt
        self.peak = max(self.peak, abs(tw))
        self.e_tw += tw * tw
        self.e_w += f.wmag * f.wmag
        if (not self.fired and self.angle >= P["TW_ANGLE"] and self.peak >= P["TW_PEAK"]
                and self.e_tw >= P["TW_FRAC"] * self.e_w):
            self.fired = True
            return EV_TWIST_CCW if self.sign > 0 else EV_TWIST_CW
        return EV_NONE


# --------------------------------------------------------------------------
# Engine  (gesture_engine.c)
# --------------------------------------------------------------------------
class GestureEngine:
    def __init__(self, P=PARAMS):
        self.P = P
        self.fe = FrontEnd(P)
        self.single, self.double = SingleTap(P), DoubleTap(P)
        self.shake = Shake(P)
        self.flip, self.qflip = FlipOver(P), QuarterFlip(P)
        self.lift = Liftoff(P)
        self.twist = Twist(P)

    def update(self, ts_us, ax, ay, az, gx, gy, gz):
        """Returns (frame, [events])."""
        f = self.fe.update(ts_us, ax, ay, az, gx, gy, gz)
        evs = []
        was_active = self.shake.active
        e = self.shake.update(f)
        if e:
            evs.append(e)
        if self.shake.active or was_active:
            # shaking (or the sample it ends on): every other detector is reset so it
            # re-arms from a clean state afterwards
            for d in (self.single, self.double, self.flip, self.qflip, self.twist):
                d.reset()
            if self.lift.state != Liftoff.WAIT_REST:
                self.lift.state = Liftoff.MOVED
            return f, evs
        for d in (self.single, self.double, self.flip, self.qflip, self.lift, self.twist):
            e = d.update(f)
            if e:
                evs.append(e)
        if any(e in (EV_LIFTOFF, EV_FLIP, EV_QFLIP) for e in evs):
            # the impact/handling of a lift or flip must not be reported as a tap
            self.single.reset()
            self.double.reset()
        return f, evs


def run_dataframe(df, P=PARAMS):
    """Run the engine over a recorded CSV (pandas DataFrame). Returns list of (n, t_s, name)."""
    eng = GestureEngine(P)
    out = []
    ts0 = int(df.ts.iloc[0])
    for row in df.itertuples(index=False):
        _, evs = eng.update(int(row.ts), row.ax, row.ay, row.az, row.gx, row.gy, row.gz)
        for e in evs:
            out.append((eng.fe.n, (int(row.ts) - ts0) * 1e-6, EVENT_NAMES[e]))
    return out
