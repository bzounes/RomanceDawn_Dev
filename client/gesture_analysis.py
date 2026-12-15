#!/usr/bin/env python3
"""
Offline analysis of the IMU characterization data and of the gesture detectors.

Usage (from the repository root or the client/ folder):

    pip install numpy pandas scipy scikit-learn matplotlib

    # full analysis: data quality, calibration, characterization, ML, detector
    # evaluation; writes figures + CSV tables + summary.md to --out
    python client/gesture_analysis.py --data client/data --out client/analysis_out

    # analyse one recording: detected gestures + annotated plot
    python client/gesture_analysis.py --file client/data/Shake/Shake_3.csv

    # also check that the C library (test/host/gesture_replay) gives identical events
    make -C test/host
    python client/gesture_analysis.py --c-replay test/host/gesture_replay

CSV columns: host_time (logger receive time), seq, ts (device us), rax..rgz
(raw counts), ax..az (g), gx..gz (deg/s).
"""
from __future__ import annotations

import argparse
import collections
import glob
import os
import re
import subprocess
import sys

import numpy as np
import pandas as pd

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gesture_model as gm  # noqa: E402

DT = 0.030
# Validated categorical slots (first three) + text inks
C1, C2, C3 = "#257de0", "#f47230", "#00b894"
INK, INK2, GRID = "#191919", "#666666", "#e5e5e5"

# Expected detector output for each dataset folder
EXPECT = {"Single_Tap": "SINGLE_TAP", "Double_Tap": "DOUBLE_TAP", "Shake": "SHAKE",
          "flip_over": "FLIP_OVER", "quarter_flip": "QUARTER_FLIP", "liftoff": "LIFTOFF"}
AXES = {"X": np.array([1, 0, 0]), "Y": np.array([0, 1, 0]), "Z": np.array([0, 0, 1])}


def expected(ds):
    return "TWIST" if ds.startswith("Yaw") else EXPECT.get(ds)


# ============================================================== loading
def file_index(path):
    m = re.search(r"_(\d+)\.csv$", path)
    return int(m.group(1)) if m else 0


def load_all(root):
    data = collections.OrderedDict()
    for d in sorted(glob.glob(os.path.join(root, "*"))):
        if not os.path.isdir(d):
            continue
        ds = os.path.basename(d)
        meta = {}
        for rp in glob.glob(os.path.join(d, "README*")):
            for line in open(rp, encoding="utf-8", errors="replace"):
                if ":" in line:
                    k, v = line.split(":", 1)
                    meta[k.strip()] = v.strip()
        files = sorted(glob.glob(os.path.join(d, "*.csv")), key=file_index)
        data[ds] = dict(meta=meta, files=[(os.path.basename(f), pd.read_csv(f)) for f in files])
    return data


def calibrated(df, P=gm.PARAMS):
    o, s, b = np.array(P["ACC_OFF"]), np.array(P["ACC_SCALE"]), np.array(P["GYRO_BIAS"])
    a = (df[["ax", "ay", "az"]].values - o) / s
    g = df[["gx", "gy", "gz"]].values - b
    return a, g


def unit(v):
    return v / np.linalg.norm(v)


def angle(u, v):
    return float(np.degrees(np.arccos(np.clip(np.dot(unit(u), unit(v)), -1, 1))))


# ============================================================== data quality
def data_quality(data, out):
    issues = []
    rows = []
    for ds, D in data.items():
        for name, df in D["files"]:
            dt = np.diff(df.ts.values) / 1000.0
            raw = df[["rax", "ray", "raz", "rgx", "rgy", "rgz"]].values
            rows.append(dict(
                dataset=ds, file=name, n=len(df), duration_s=(df.ts.iloc[-1] - df.ts.iloc[0]) / 1e6,
                dt_ms_med=np.median(dt), dt_ms_min=dt.min(), dt_ms_max=dt.max(), gaps=int((dt > 45).sum()),
                seq_missing=bool(df.seq.isna().all()),
                acc_sat=int((np.abs(raw[:, :3]) >= 32767).any(1).sum()),
                gyro_sat=int((np.abs(raw[:, 3:]) >= 32767).any(1).sum()),
                pkt_not4=int((df.groupby("host_time").size() != 4).sum()),
            ))
    Q = pd.DataFrame(rows)
    Q.to_csv(os.path.join(out, "quality_per_file.csv"), index=False)
    agg = Q.groupby("dataset").agg(files=("n", "size"), samples=("n", "sum"), dur_s=("duration_s", "median"),
                                   dt_ms=("dt_ms_med", "median"), dt_min=("dt_ms_min", "min"), dt_max=("dt_ms_max", "max"),
                                   gaps=("gaps", "sum"), acc_sat_samples=("acc_sat", "sum"),
                                   gyro_sat_samples=("gyro_sat", "sum"))
    agg.to_csv(os.path.join(out, "quality_per_dataset.csv"))

    # full-scale range actually used by the sensor (raw counts per physical unit)
    allf = pd.concat([df for D in data.values() for _, df in D["files"]])
    ma = allf.ax.abs() > 0.3
    mg = allf.gx.abs() > 20
    acc_lsb = float(np.median(allf.rax[ma] / allf.ax[ma]))
    gyr_lsb = float(np.median(allf.rgx[mg] / allf.gx[mg]))
    exact = float(np.isclose(allf.ax, allf.rax / 16384).mean())
    fsr = dict(acc_lsb_per_g=acc_lsb, gyro_lsb_per_dps=gyr_lsb,
               acc_fsr_g=32768 / acc_lsb, gyro_fsr_dps=32768 / gyr_lsb, raw_scaled_same_sample=exact,
               acc_max_g=float(allf[["ax", "ay", "az"]].abs().max().max()),
               gyro_max_dps=float(allf[["gx", "gy", "gz"]].abs().max().max()))
    if fsr["acc_fsr_g"] < 3:
        issues.append(f"Accelerometer runs at +/-{fsr['acc_fsr_g']:.0f} g ({acc_lsb:.0f} LSB/g), README says +/-8 g; "
                      f"data clips at +/-{fsr['acc_max_g']:.2f} g")
    if fsr["gyro_fsr_dps"] < 300:
        issues.append(f"Gyro runs at +/-{fsr['gyro_fsr_dps']:.0f} dps ({gyr_lsb:.0f} LSB/dps), README says +/-2000 dps; "
                      f"data clips at +/-{fsr['gyro_max_dps']:.0f} dps")
    if exact < 0.5:
        issues.append(f"Raw and scaled columns come from different reads: only {exact:.1%} of rows satisfy ax == rax/16384")
    if Q.seq_missing.all():
        issues.append("'seq' column is empty in every file (packet-loss detection impossible from the log)")
    if Q.gaps.sum() == 0:
        issues.append(f"No dropped samples: dt = {Q.dt_ms_med.median():.2f} ms "
                      f"(range {Q.dt_ms_min.min():.2f}-{Q.dt_ms_max.max():.2f} ms)")
    for ds, D in data.items():
        if len(D["files"]) and any(not n.endswith(".csv") for n, _ in D["files"]):
            issues.append(f"{ds}: unexpected files")
    return Q, agg, fsr, issues


def readme_checks(data):
    """Compare README title/description claims with what the data shows."""
    out = []
    for ds, D in data.items():
        title = D["meta"].get("Title", "")
        desc = D["meta"].get("Description", "")
        m = re.match(r"(Stationary|Holding|Yaw)_(neg_)?([XYZ])$", ds)
        if m:
            sign = -1 if m.group(2) else 1
            want = sign * AXES[m.group(3)]
            gs = np.array([unit(calibrated(df)[0].mean(0)) for _, df in D["files"]])
            meas = unit(gs.mean(0))
            ang = angle(meas, want)
            tsign = "Negative" if "Negative" in title else ("Positive" if "Positive" in title else "?")
            tax = re.search(r"(Negative|Positive)\s+([XYZ])", title)
            claim = (-1 if tsign == "Negative" else 1) * AXES[tax.group(2)] if tax else None
            ok_title = claim is not None and np.allclose(claim, want)
            d_ax = re.search(r"(negative|positi?ve)\s+([XYZ])\s+direction", desc, re.I)
            ok_desc = True
            if d_ax:
                dsgn = -1 if d_ax.group(1).lower().startswith("neg") else 1
                ok_desc = np.allclose(dsgn * AXES[d_ax.group(2).upper()], want)
            out.append(dict(dataset=ds, title=title, measured_up=np.round(meas, 2).tolist(),
                            deg_from_folder_axis=round(ang, 1), title_matches_folder=ok_title,
                            description_matches_folder=ok_desc))
        m = re.match(r"Rotating_([XYZ])$", ds)
        if m:
            axes = []
            for _, df in D["files"]:
                _, g = calibrated(df)
                w, v = np.linalg.eigh(g.T @ g)
                axes.append(np.abs(v[:, -1]))
            dom = "XYZ"[int(np.argmax(np.mean(axes, 0)))]
            out.append(dict(dataset=ds, title=title, measured_rotation_axis=dom,
                            title_matches_folder=dom == m.group(1), description_matches_folder=dom == m.group(1)))
        if "double tapping" in desc.lower() and ds == "Single_Tap":
            out.append(dict(dataset=ds, title=title, note="description says 'double tapping'",
                            title_matches_folder=True, description_matches_folder=False))
    return pd.DataFrame(out)


# ============================================================== calibration
def calibration(data, out):
    from scipy.optimize import least_squares
    stat = []
    for ds, D in data.items():
        if not ds.startswith("Stationary"):
            continue
        for name, df in D["files"]:
            g = df[["gx", "gy", "gz"]].values
            if np.linalg.norm(g - g.mean(0), axis=1).max() > 3:    # disturbed recording
                continue
            stat.append(dict(ds=ds, file=name, a=df[["ax", "ay", "az"]].values.mean(0), g=g.mean(0),
                             gstd=float(np.sqrt(g.var(0).sum())), astd=float(np.sqrt(df[["ax", "ay", "az"]].values.var(0).sum()))))
    A = np.array([s["a"] for s in stat])

    def res(p):
        return np.linalg.norm((A - p[:3]) / p[3:], axis=1) - 1

    p = least_squares(res, [0, 0, 0, 1, 1, 1]).x
    gb = np.mean([s["g"] for s in stat], 0)
    hold = {}
    for ds, D in data.items():
        if ds.startswith(("Holding", "Stationary")):
            raw = np.mean([np.linalg.norm(df[["ax", "ay", "az"]].values.mean(0)) for _, df in D["files"]])
            cal = np.mean([np.linalg.norm(((df[["ax", "ay", "az"]].values - p[:3]) / p[3:]).mean(0)) for _, df in D["files"]])
            hold[ds] = (raw, cal)
    cal = dict(acc_off=p[:3], acc_scale=p[3:], gyro_bias=gb,
               gyro_bias_sd=np.std([s["g"] for s in stat], 0), resid_before=float(np.abs(np.linalg.norm(A, axis=1) - 1).max()),
               resid_after=float(np.abs(res(p)).max()), gyro_noise=float(np.median([s["gstd"] for s in stat])),
               acc_noise=float(np.median([s["astd"] for s in stat])), gmag=hold, n_files=len(stat))
    return cal


# ============================================================== characterization
def frames(df, P=gm.PARAMS):
    fe = gm.FrontEnd(P)
    return [fe.update(int(r.ts), r.ax, r.ay, r.az, r.gx, r.gy, r.gz) for r in df.itertuples(index=False)]


def characterize(data):
    """Per-file gesture features used in the report and the ML section."""
    rows = []
    for ds, D in data.items():
        for name, df in D["files"]:
            a, g = calibrated(df)
            am, wm = np.linalg.norm(a, axis=1), np.linalg.norm(g, axis=1)
            j = np.r_[0, np.linalg.norm(np.diff(a, axis=0), axis=1)]
            act = np.where(wm > 30)[0]
            pk = sorted(j, reverse=True)
            fr = frames(df)
            tw = np.array([f.twist for f in fr])
            # dominant |a| frequency
            x = am - am.mean()
            spec = np.abs(np.fft.rfft(x * np.hanning(len(x))))
            fq = np.fft.rfftfreq(len(x), DT)
            rows.append(dict(
                dataset=ds, file=name,
                pose_change_deg=angle(a[:8].mean(0), a[-8:].mean(0)),
                starts_in_motion=bool(wm[:8].mean() > 15),
                motion_start_s=act[0] * DT if len(act) else np.nan,
                motion_end_s=act[-1] * DT if len(act) else np.nan,
                amag_max=am.max(), amag_min=am.min(), wmag_max=wm.max(),
                jerk1=pk[0], jerk2=pk[1], jerk3=pk[2],
                twist_share=float((tw ** 2).sum() / max((wm ** 2).sum(), 1e-9)),
                net_twist_deg=float(tw.sum() * DT),
                dom_freq_hz=float(fq[1:][np.argmax(spec[1:])]),
                gyro_sat=int((np.abs(df[["rgx", "rgy", "rgz"]].values) >= 32767).any(1).sum()),
                acc_sat=int((np.abs(df[["rax", "ray", "raz"]].values) >= 32767).any(1).sum()),
            ))
    return pd.DataFrame(rows)


def tap_intervals(data):
    from scipy.signal import find_peaks
    ipi = []
    for _, df in data.get("Double_Tap", {"files": []})["files"]:
        a, _ = calibrated(df)
        j = np.r_[0, np.linalg.norm(np.diff(a, axis=0), axis=1)]
        p, _ = find_peaks(j, height=0.15, distance=5)
        p = p[np.argsort(j[p])[::-1]][:2]
        if len(p) == 2:
            ipi.append(abs(p[0] - p[1]) * DT)
    return np.array(ipi)


# ============================================================== ML
def window_features(a, g, s, e):
    """Rotation-invariant features of samples [s, e)."""
    a, g = a[s:e], g[s:e]
    am, wm = np.linalg.norm(a, axis=1), np.linalg.norm(g, axis=1)
    j = np.r_[0, np.linalg.norm(np.diff(a, axis=0), axis=1)]
    js = np.sort(j)[::-1]
    gu = a / np.maximum(am[:, None], 1e-6)
    tw = (g * gu).sum(1)
    top2 = np.argsort(j)[::-1][:2]
    x = am - am.mean()
    spec = np.abs(np.fft.rfft(x * np.hanning(len(x))))
    fq = np.fft.rfftfreq(len(x), DT)
    return dict(
        amag_mean=am.mean(), amag_std=am.std(), amag_max=am.max(), amag_min=am.min(),
        jerk_max=js[0], jerk_2nd=js[1], jerk_3rd=js[2], jerk_n03=(j > 0.3).sum(), jerk_n15=(j > 1.5).sum(),
        jerk_gap_top2=abs(int(top2[0]) - int(top2[1])) * DT,
        w_mean=wm.mean(), w_max=wm.max(), w_std=wm.std(), w_sat=(wm > 240).mean(),
        pose_change=angle(a[:5].mean(0), a[-5:].mean(0)),
        twist_share=(tw ** 2).sum() / max((wm ** 2).sum(), 1e-9), twist_abs_deg=np.abs(tw).sum() * DT,
        twist_net_deg=abs(tw.sum()) * DT, dom_freq=fq[1:][np.argmax(spec[1:])],
        gyro_std=float(np.sqrt(g.var(0).sum())),
    )


CLASS_OF = {"Single_Tap": "single_tap", "Double_Tap": "double_tap", "Shake": "shake", "flip_over": "flip_over",
            "quarter_flip": "quarter_flip", "liftoff": "liftoff", "walking": "walking"}


def class_of(ds):
    if ds.startswith("Yaw"):
        return "twist"
    if ds.startswith("Stationary"):
        return "stationary"
    if ds.startswith("Holding"):
        return "holding"
    if ds.startswith("Rotating"):
        return "rotating"
    return CLASS_OF.get(ds)


def build_windows(data, W=66):
    """One 2.0 s window per gesture recording centred on the activity; 3 windows per continuous recording."""
    rows = []
    for ds, D in data.items():
        cls = class_of(ds)
        if cls is None:
            continue
        for name, df in D["files"]:
            a, g = calibrated(df)
            n = len(a)
            if cls in ("single_tap", "double_tap", "shake", "flip_over", "quarter_flip", "liftoff"):
                act = np.convolve(np.linalg.norm(g, axis=1) / 100 + np.r_[0, np.linalg.norm(np.diff(a, axis=0), axis=1)],
                                  np.ones(15), "same")
                c = int(np.argmax(act))
                s = int(np.clip(c - W // 2, 0, max(0, n - W)))
                starts = [s]
            else:
                starts = list(range(0, n - W + 1, max(W, (n - W) // 2 or W)))[:3]
            for s in starts:
                f = window_features(a, g, s, min(n, s + W))
                f.update(cls=cls, dataset=ds, file=name)
                rows.append(f)
    return pd.DataFrame(rows)


def ml_models(data, out, plot):
    from sklearn.ensemble import RandomForestClassifier
    from sklearn.metrics import confusion_matrix, classification_report
    from sklearn.model_selection import StratifiedGroupKFold, cross_val_predict
    from sklearn.tree import DecisionTreeClassifier, export_text

    Wd = build_windows(data)
    feats = [c for c in Wd.columns if c not in ("cls", "dataset", "file")]
    X, y, grp = Wd[feats].values, Wd.cls.values, (Wd.dataset + "/" + Wd.file).values
    cv = StratifiedGroupKFold(5, shuffle=True, random_state=0)
    rf = RandomForestClassifier(400, min_samples_leaf=2, class_weight="balanced", random_state=0)
    pred = cross_val_predict(rf, X, y, groups=grp, cv=cv)
    labels = sorted(set(y))
    cm = pd.DataFrame(confusion_matrix(y, pred, labels=labels), index=labels, columns=labels)
    rep = classification_report(y, pred, digits=3, zero_division=0)
    rf.fit(X, y)
    imp = pd.Series(rf.feature_importances_, index=feats).sort_values(ascending=False)
    dt = DecisionTreeClassifier(max_depth=6, min_samples_leaf=3, class_weight="balanced", random_state=0)
    dt_pred = cross_val_predict(dt, X, y, groups=grp, cv=cv)
    dt_acc = float((dt_pred == y).mean())
    dt.fit(X, y)
    tree_txt = export_text(dt, feature_names=feats, decimals=2)
    Wd.to_csv(os.path.join(out, "ml_window_features.csv"), index=False)
    cm.to_csv(os.path.join(out, "ml_rf_confusion.csv"))

    # tap-impulse tree (how the tap thresholds were chosen)
    T = tap_candidates(data)
    tf = ["jpk", "pre_w", "post_w", "pre_astd", "a1", "a2"]
    tree = DecisionTreeClassifier(max_depth=3, min_samples_leaf=5, class_weight="balanced", random_state=0)
    tp = cross_val_predict(tree, T[tf].values, T.y.values, groups=T.file.values, cv=cv)
    tcm = confusion_matrix(T.y.values, tp).tolist()
    tree.fit(T[tf].values, T.y.values)
    tap_tree = export_text(tree, feature_names=tf, decimals=3)
    T.to_csv(os.path.join(out, "tap_candidates.csv"), index=False)

    if plot:
        plot_confusion(cm, os.path.join(out, "fig_ml_confusion.png"))
        plot_tap_scatter(T, os.path.join(out, "fig_tap_context.png"))
    return dict(cm=cm, report=rep, importance=imp, rf_acc=float((pred == y).mean()), dt_acc=dt_acc, tree=tree_txt,
                tap_tree=tap_tree, tap_cv=tcm, n_windows=len(Wd))


def tap_candidates(data):
    """Every jerk peak >= 0.3 g with its context features; label 1 = true tap."""
    rows = []
    for ds, D in data.items():
        if ds.startswith("Stationary"):
            continue
        for name, df in D["files"]:
            a, g = calibrated(df)
            j = np.r_[0, np.linalg.norm(np.diff(a, axis=0), axis=1)]
            wm, am = np.linalg.norm(g, axis=1), np.linalg.norm(a, axis=1)
            cand = [p for p in range(10, len(j) - 6) if j[p] >= 0.3 and j[p] >= j[p - 1] and j[p] > j[p + 1]]
            lab = {}
            if ds in ("Single_Tap", "Double_Tap") and cand:
                order = sorted(cand, key=lambda q: -j[q])
                lab[order[0]] = 1
                if ds == "Double_Tap":
                    for q in order[1:]:
                        if abs(q - order[0]) >= 5:
                            lab[q] = 1
                            break
            for p in cand:
                if ds in ("Single_Tap", "Double_Tap") and p not in lab:
                    continue
                lo = max(0, p - 31)
                rows.append(dict(dataset=ds, file=f"{ds}/{name}", p=p, y=lab.get(p, 0), jpk=j[p],
                                 pre_w=wm[p - 10:p - 1].mean(), post_w=wm[p + 2:p + 6].mean(),
                                 pre_astd=am[lo:p - 1].std(), a1=am[p + 1] - 1, a2=am[p + 2] - 1))
    return pd.DataFrame(rows)


# ============================================================== detector evaluation
def evaluate(data, P=gm.PARAMS):
    rows = []
    for ds, D in data.items():
        exp = expected(ds)
        for name, df in D["files"]:
            ev = gm.run_dataframe(df, P)
            names = [e[2] for e in ev]
            base = [n.replace("_CW", "").replace("_CCW", "") for n in names]
            fr = None
            evaluable = True
            if exp in ("FLIP_OVER", "QUARTER_FLIP", "LIFTOFF"):
                fr = frames(df, P)
                first_move = next((f.n for f in fr if f.wmag >= P["MOVE_W"]), len(fr))
                if exp == "LIFTOFF":
                    evaluable = any(f.rest for f in fr[:first_move])
                else:
                    evaluable = any(f.steady for f in fr[:first_move])
            first_t = next((t for (_, t, n) in ev if n.replace("_CW", "").replace("_CCW", "") == exp), np.nan)
            rows.append(dict(dataset=ds, file=name, expected=exp, events=";".join(names),
                             hit=exp in base if exp else None,
                             false_events=sum(1 for b in base if b != exp),
                             evaluable=evaluable, first_hit_s=first_t))
    return pd.DataFrame(rows)


def summarize_eval(E):
    out = []
    for ds, G in E.groupby("dataset", sort=False):
        exp = G.expected.iloc[0]
        ev = G[G.evaluable]
        out.append(dict(dataset=ds, expected=exp or "-", files=len(G),
                        recall=f"{int(G.hit.sum())}/{len(G)}" if exp else "-",
                        recall_evaluable=f"{int(ev.hit.sum())}/{len(ev)}" if exp else "-",
                        files_with_false_events=int((G.false_events > 0).sum()),
                        false_events=int(G.false_events.sum())))
    S = pd.DataFrame(out)
    pos = E[E.expected.notna()]
    neg = E[E.expected.isna()]
    tot = dict(gesture_recall=float(pos.hit.mean()), gesture_recall_evaluable=float(pos[pos.evaluable].hit.mean()),
               negative_files_clean=float((neg.false_events == 0).mean()),
               false_events_total=int(E.false_events.sum()))
    return S, tot


def sensitivity(data, keys, scales=(0.8, 0.9, 1.1, 1.2)):
    def score(P):
        E = evaluate(data, P)
        return E[E.evaluable & E.expected.notna()].hit.mean(), int(E.false_events.sum())

    base = score(gm.PARAMS)
    rows = [dict(param="(baseline)", scale=1.0, recall=base[0], false_events=base[1])]
    for k in keys:
        for s in scales:
            P = dict(gm.PARAMS)
            v = P[k]
            P[k] = type(v)(round(v * s)) if isinstance(v, int) else v * s
            r, fe = score(P)
            rows.append(dict(param=k, scale=s, value=P[k], recall=r, false_events=fe))
    return pd.DataFrame(rows)


def compare_c(data_root, binary):
    files = sorted(glob.glob(os.path.join(data_root, "*", "*.csv")))
    res = subprocess.run([binary] + files, capture_output=True, text=True, check=True)
    C = collections.defaultdict(list)
    for line in res.stdout.splitlines():
        f, n, _, e = line.rsplit(",", 3)
        C[f].append((int(n), e))
    mism = []
    total = 0
    for f in files:
        py = [(n, e) for n, _, e in gm.run_dataframe(pd.read_csv(f))]
        total += len(py)
        if py != C.get(f, []):
            mism.append((f, py, C.get(f, [])))
    return total, mism


# ============================================================== plots
def _style(ax):
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(INK2)
    ax.tick_params(colors=INK2, labelsize=8)
    ax.grid(True, color=GRID, lw=0.6)
    ax.set_axisbelow(True)


def plot_recording(df, events, title, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    a, g = calibrated(df)
    t = (df.ts.values - df.ts.values[0]) / 1e6
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(9, 5), sharex=True, dpi=110)
    for k, (c, lab) in enumerate(zip((C1, C2, C3), "xyz")):
        ax1.plot(t, a[:, k], color=c, lw=1.4, label=f"a{lab}")
        ax2.plot(t, g[:, k], color=c, lw=1.4, label=f"g{lab}")
    ax1.plot(t, np.linalg.norm(a, axis=1), color=INK, lw=1.6, label="|a|")
    ax1.set_ylabel("accel (g)", color=INK2, fontsize=9)
    ax2.set_ylabel("gyro (deg/s)", color=INK2, fontsize=9)
    ax2.set_xlabel("time (s)", color=INK2, fontsize=9)
    for ax in (ax1, ax2):
        _style(ax)
        for _, te, name in events:
            ax.axvline(te, color=INK2, lw=1, ls="--")
    for _, te, name in events:
        ax1.text(te, ax1.get_ylim()[1], " " + name, color=INK, fontsize=8, va="top")
    ax1.legend(ncol=4, fontsize=8, frameon=False, loc="lower right")
    ax2.legend(ncol=3, fontsize=8, frameon=False, loc="lower right")
    ax1.set_title(title, color=INK, fontsize=10, loc="left")
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def plot_examples(data, out):
    picks = {"Single_Tap": 10, "Double_Tap": 3, "Shake": 3, "flip_over": 21, "quarter_flip": 11,
             "liftoff": 3, "Yaw_Z": 6, "walking": 2}
    for ds, k in picks.items():
        if ds not in data or len(data[ds]["files"]) < k:
            continue
        name, df = data[ds]["files"][k - 1]
        plot_recording(df, gm.run_dataframe(df), f"{ds}/{name} (dashed = detector output)",
                       os.path.join(out, f"fig_example_{ds}.png"))


def plot_confusion(cm, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    norm = cm.values / cm.values.sum(1, keepdims=True)
    fig, ax = plt.subplots(figsize=(7.5, 6.2), dpi=110)
    ax.imshow(norm, cmap="Blues", vmin=0, vmax=1)
    ax.set_xticks(range(len(cm)), cm.columns, rotation=45, ha="right", fontsize=8, color=INK2)
    ax.set_yticks(range(len(cm)), cm.index, fontsize=8, color=INK2)
    for i in range(len(cm)):
        for j in range(len(cm)):
            if cm.values[i, j]:
                ax.text(j, i, cm.values[i, j], ha="center", va="center", fontsize=8,
                        color="#ffffff" if norm[i, j] > 0.6 else INK)
    ax.set_xlabel("predicted", color=INK2)
    ax.set_ylabel("true", color=INK2)
    ax.set_title("Random forest, 5-fold grouped CV (counts; shade = row share)", fontsize=10, color=INK, loc="left")
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def plot_tap_scatter(T, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    P = gm.PARAMS
    fig, axs = plt.subplots(1, 2, figsize=(11, 4.4), dpi=110)
    groups = [("other impulses (yaw, rotate, flips, liftoff)", T[(T.y == 0) & (T.dataset != "walking") & (T.dataset != "Shake")], C2),
              ("walking steps", T[T.dataset == "walking"], C3), ("taps", T[T.y == 1], C1)]
    for lab, G, c in groups:
        axs[0].scatter(G.pre_w, G.post_w, s=14, color=c, alpha=0.75, label=lab, edgecolors="white", linewidths=0.4)
        axs[1].scatter(G.pre_astd, G.jpk, s=14, color=c, alpha=0.75, label=lab, edgecolors="white", linewidths=0.4)
    axs[0].axvline(P["TAP_PRE_W_MAX"], color=INK2, ls="--", lw=1)
    axs[0].axhline(P["TAP_POST_W_MAX"], color=INK2, ls="--", lw=1)
    axs[0].set_xlabel("mean |w| before impulse (deg/s)", color=INK2, fontsize=9)
    axs[0].set_ylabel("mean |w| after impulse (deg/s)", color=INK2, fontsize=9)
    axs[0].set_title("Taps happen while the device is calm (shake omitted)", fontsize=10, color=INK, loc="left")
    axs[1].axvline(P["TAP_PRE_ASTD_MAX"], color=INK2, ls="--", lw=1)
    axs[1].set_xlabel("std of |a| over the 0.9 s before (g)", color=INK2, fontsize=9)
    axs[1].set_ylabel("impulse jerk (g)", color=INK2, fontsize=9)
    axs[1].set_yscale("log")
    axs[1].set_title("Walking steps: weak impulses in a busy context", fontsize=10, color=INK, loc="left")
    for ax in axs:
        _style(ax)
    axs[0].legend(fontsize=8, frameon=False)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def plot_pose_and_twist(CH, data, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    P = gm.PARAMS
    fig, ax = plt.subplots(figsize=(8, 3.6), dpi=110)
    bins = np.arange(0, 185, 5)
    for ds, c, lab in (("liftoff", C3, "liftoff"), ("quarter_flip", C2, "quarter flip"), ("flip_over", C1, "flip over")):
        ax.hist(CH[CH.dataset == ds].pose_change_deg, bins=bins, color=c, label=lab, edgecolor="white", linewidth=1)
    for v in (P["QFLIP_MIN_ANGLE"], P["QFLIP_MAX_ANGLE"], P["FLIP_MIN_ANGLE"]):
        ax.axvline(v, color=INK2, ls="--", lw=1)
    ax.set_xlabel("gravity direction change, start vs end of recording (deg)", color=INK2, fontsize=9)
    ax.set_ylabel("recordings", color=INK2, fontsize=9)
    ax.set_title("Pose change separates flip over from quarter flip", fontsize=10, color=INK, loc="left")
    ax.legend(fontsize=8, frameon=False)
    _style(ax)
    fig.tight_layout()
    fig.savefig(os.path.join(out, "fig_pose_change.png"))
    plt.close(fig)

    # twist strokes: yaw vs walking
    rows = []
    for ds, D in data.items():
        if not (ds.startswith("Yaw") or ds == "walking"):
            continue
        for name, df in D["files"]:
            fr = frames(df)
            sign, ang, pk = 0, 0.0, 0.0
            for f in fr + [None]:
                tw = f.twist if f else 0.0
                s = 1 if tw >= P["TW_ON"] else (-1 if tw <= -P["TW_ON"] else 0)
                if s != sign:
                    if sign != 0 and ang >= 30:
                        rows.append(dict(grp="walking" if ds == "walking" else "yaw", angle=ang, peak=pk))
                    sign, ang, pk = s, 0.0, 0.0
                if s:
                    ang += abs(tw) * f.dt
                    pk = max(pk, abs(tw))
    S = pd.DataFrame(rows)
    fig, ax = plt.subplots(figsize=(8, 4), dpi=110)
    for grp, c in (("yaw", C1), ("walking", C2)):
        G = S[S.grp == grp]
        ax.scatter(G.peak, G.angle, s=16, color=c, alpha=0.8, label=f"{grp} strokes", edgecolors="white", linewidths=0.4)
    ax.axvline(P["TW_PEAK"], color=INK2, ls="--", lw=1)
    ax.axhline(P["TW_ANGLE"], color=INK2, ls="--", lw=1)
    ax.set_xlabel("stroke peak rate about gravity (deg/s; gyro clips at 250)", color=INK2, fontsize=9)
    ax.set_ylabel("stroke angle (deg)", color=INK2, fontsize=9)
    ax.set_yscale("log")
    ax.set_title("Twist strokes vs body turns while walking", fontsize=10, color=INK, loc="left")
    ax.legend(fontsize=8, frameon=False)
    _style(ax)
    fig.tight_layout()
    fig.savefig(os.path.join(out, "fig_twist_strokes.png"))
    plt.close(fig)
    return S


def plot_saturation(agg, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    A = agg[(agg.acc_sat_samples > 0) | (agg.gyro_sat_samples > 0)].copy()
    A["acc"] = A.acc_sat_samples / A.samples * 100
    A["gyr"] = A.gyro_sat_samples / A.samples * 100
    A = A.sort_values("gyr")
    y = np.arange(len(A))
    fig, ax = plt.subplots(figsize=(8, 4.6), dpi=110)
    ax.barh(y - 0.2, A.gyr, height=0.38, color=C1, label="gyro clipped (+/-250 dps)")
    ax.barh(y + 0.2, A.acc, height=0.38, color=C2, label="accel clipped (+/-2 g)")
    ax.set_yticks(y, A.index, fontsize=8, color=INK2)
    ax.set_xlabel("% of samples with at least one axis at full scale", color=INK2, fontsize=9)
    ax.set_title("Sensor saturation by dataset (range is +/-2 g / +/-250 dps, not +/-8 g / +/-2000 dps)",
                 fontsize=10, color=INK, loc="left")
    ax.legend(fontsize=8, frameon=False, loc="lower right")
    _style(ax)
    fig.tight_layout()
    fig.savefig(os.path.join(out, "fig_saturation.png"))
    plt.close(fig)


# ============================================================== main
def md_table(df, floatfmt=".3f"):
    cols = list(df.columns)
    lines = ["| " + " | ".join(map(str, cols)) + " |", "|" + "---|" * len(cols)]
    for _, r in df.iterrows():
        cells = []
        for c in cols:
            v = r[c]
            cells.append(format(v, floatfmt) if isinstance(v, (float, np.floating)) else str(v))
        lines.append("| " + " | ".join(cells) + " |")
    return "\n".join(lines)


def run_single(path, plot):
    df = pd.read_csv(path)
    ev = gm.run_dataframe(df)
    print(f"{path}: {len(df)} samples, {(df.ts.iloc[-1] - df.ts.iloc[0]) / 1e6:.2f} s")
    for n, t, name in ev:
        print(f"  t={t:6.2f} s  sample {n:4d}  {name}")
    if not ev:
        print("  (no gestures detected)")
    if plot:
        out = os.path.splitext(path)[0] + "_gestures.png"
        plot_recording(df, ev, os.path.basename(path), out)
        print("plot:", out)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    here = os.path.dirname(os.path.abspath(__file__))
    ap.add_argument("--data", default=os.path.join(here, "data"))
    ap.add_argument("--out", default=os.path.join(here, "analysis_out"))
    ap.add_argument("--file", help="analyse a single CSV recording")
    ap.add_argument("--c-replay", help="path to test/host/gesture_replay to check C/Python parity")
    ap.add_argument("--no-plots", action="store_true")
    ap.add_argument("--no-sensitivity", action="store_true")
    args = ap.parse_args()
    plot = not args.no_plots

    if args.file:
        run_single(args.file, plot)
        return

    os.makedirs(args.out, exist_ok=True)
    data = load_all(args.data)
    print(f"loaded {sum(len(D['files']) for D in data.values())} files from {len(data)} datasets")
    md = ["# Gesture data analysis (generated by gesture_analysis.py)\n"]

    Q, agg, fsr, issues = data_quality(data, args.out)
    md += ["## Data quality\n", md_table(agg.reset_index(), ".2f"), "",
           "Sensor full-scale actually used: " + ", ".join(f"{k}={v:.4g}" for k, v in fsr.items()), ""]
    md += ["Findings:\n"] + [f"- {s}" for s in issues] + [""]

    R = readme_checks(data)
    R.to_csv(os.path.join(args.out, "readme_checks.csv"), index=False)
    md += ["## README vs data\n", md_table(R.fillna("")), ""]

    cal = calibration(data, args.out)
    md += ["## Calibration\n",
           f"- accel offset (g): {np.round(cal['acc_off'], 4).tolist()}  scale: {np.round(cal['acc_scale'], 4).tolist()}",
           f"- |g| residual: {cal['resid_before']:.4f} g before, {cal['resid_after']:.4f} g after ({cal['n_files']} undisturbed stationary files)",
           f"- gyro bias (dps): {np.round(cal['gyro_bias'], 3).tolist()} (sd between files {np.round(cal['gyro_bias_sd'], 3).tolist()})",
           f"- noise at rest: gyro {cal['gyro_noise']:.3f} dps rms (3-axis), accel {cal['acc_noise'] * 1000:.1f} mg rms",
           "", "| dataset | mean abs(g) raw | after calibration |", "|---|---|---|"]
    md += [f"| {k} | {v[0]:.3f} | {v[1]:.3f} |" for k, v in cal["gmag"].items()] + [""]

    CH = characterize(data)
    CH.to_csv(os.path.join(args.out, "characterization_per_file.csv"), index=False)
    ch = CH.groupby("dataset").agg(pose_change=("pose_change_deg", "median"), pose_min=("pose_change_deg", "min"),
                                   pose_max=("pose_change_deg", "max"), starts_in_motion=("starts_in_motion", "sum"),
                                   amag_max=("amag_max", "median"), wmag_max=("wmag_max", "median"),
                                   jerk1=("jerk1", "median"), jerk3=("jerk3", "median"),
                                   twist_share=("twist_share", "median"), dom_freq_hz=("dom_freq_hz", "median"))
    ipi = tap_intervals(data)
    md += ["## Gesture characterization (medians per dataset)\n", md_table(ch.reset_index(), ".2f"), "",
           f"Double-tap interval: median {np.median(ipi):.2f} s, 5-95 % {np.quantile(ipi, .05):.2f}-{np.quantile(ipi, .95):.2f} s", ""]

    print("training ML models ...")
    ml = ml_models(data, args.out, plot)
    md += ["## Machine learning\n",
           f"Random forest on {ml['n_windows']} rotation-invariant windows, 5-fold CV grouped by recording: "
           f"accuracy {ml['rf_acc']:.3f}; depth-6 decision tree {ml['dt_acc']:.3f}.\n",
           "```", ml["report"], "```", "", "Confusion matrix (rows = true):\n", md_table(ml["cm"].reset_index()), "",
           "Top features:\n", md_table(ml["importance"].head(10).rename("importance").reset_index()), "",
           f"Tap-impulse decision tree (CV confusion [[TN, FP], [FN, TP]] = {ml['tap_cv']}):\n",
           "```", ml["tap_tree"], "```", ""]

    print("evaluating streaming detectors ...")
    E = evaluate(data)
    E.to_csv(os.path.join(args.out, "detector_events_per_file.csv"), index=False)
    S, tot = summarize_eval(E)
    lat = E[E.hit == True].groupby("dataset").first_hit_s.median()  # noqa: E712
    md += ["## Streaming detector evaluation (gesture_model.py == C library)\n", md_table(S), "",
           "Totals: " + ", ".join(f"{k}={v:.3f}" if isinstance(v, float) else f"{k}={v}" for k, v in tot.items()), "",
           "'evaluable' = the recording contains the steady/rest period that precedes the gesture "
           "(several recordings start while the device is already moving).", ""]

    if not args.no_sensitivity:
        print("sensitivity sweep ...")
        SS = sensitivity(data, ["TAP_J_MIN", "TAP_PRE_W_MAX", "TAP_POST_W_MAX", "TAP_PRE_ASTD_MAX", "SHAKE_J",
                                "FLIP_MIN_ANGLE", "QFLIP_MIN_PEAK_W", "LIFT_DV", "REST_GYRO_STD", "TW_PEAK", "TW_ANGLE"])
        SS.to_csv(os.path.join(args.out, "sensitivity.csv"), index=False)
        md += ["## Parameter sensitivity (each parameter scaled alone)\n", md_table(SS), ""]

    if args.c_replay:
        total, mism = compare_c(args.data, args.c_replay)
        md += ["## C library parity\n", f"{total} events, {len(mism)} files differ between C and Python.", ""]
        print(f"C parity: {total} events, {len(mism)} mismatching files")

    if plot:
        print("plotting ...")
        plot_examples(data, args.out)
        plot_pose_and_twist(CH, data, args.out)
        plot_saturation(agg, args.out)

    with open(os.path.join(args.out, "summary.md"), "w") as fh:
        fh.write("\n".join(md))
    print(S.to_string(index=False))
    print(tot)
    print("wrote", os.path.join(args.out, "summary.md"))


if __name__ == "__main__":
    main()
