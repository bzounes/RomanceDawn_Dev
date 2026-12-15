# IMU characterization & gesture detection — analysis report

Data: `client/data/` — 29 datasets, 605 recordings, 81 k samples (≈ 45 min), MPU6050 sampled every 30 ms
(33.3 Hz), streamed over BLE in packets of 4 samples. Recorded 2026‑12‑14 in one ~1.4 h session.

Deliverables

| What | Where |
|---|---|
| Embedded detectors (one `.h/.c` per gesture + shared front end + engine) | `lib/gesture_detect/` |
| Parameters | `lib/gesture_detect/gesture_config.h` |
| Python reference model (line‑by‑line mirror of the C code) | `client/gesture_model.py` |
| Offline analysis script | `client/gesture_analysis.py` |
| Generated tables + figures | `client/analysis_out/` (`summary.md`, `fig_*.png`, `*.csv`) |
| Host test: replays CSVs through the C library | `test/host/gesture_replay.c`, `test/host/Makefile` |

```bash
pip install numpy pandas scipy scikit-learn matplotlib
make -C test/host
python client/gesture_analysis.py --c-replay test/host/gesture_replay     # full report
python client/gesture_analysis.py --file client/data/Shake/Shake_3.csv    # one recording
```

---

## 1. Headline results

| Gesture | Detected (all recordings) | Detected (evaluable recordings¹) | False events in its own recordings |
|---|---|---|---|
| Single tap | 94 / 100 | 94 / 100 | 1 (quarter flip, the device really was rotated 74°) |
| Double tap | 93 / 100 | 93 / 100 | 3 (reported as single tap) |
| Shake | 100 / 100 | 100 / 100 | 0 |
| Flip over | 15 / 25 | 14 / 15 | 1 (119° flip → quarter flip) |
| Quarter flip | 20 / 25 | 20 / 20 | 0 |
| Liftoff | 16 / 25 | 16 / 16 | 1 (later handling bump → single tap) |
| Twist (yaw), 7 datasets | 68 / 70 | 68 / 70 | 1 |

Negative recordings (stationary ×60, holding ×60, rotating ×30, walking ×10): **158 / 160 clean**
(1 double tap in `Holding_Z_2`, which really contains two knocks 0.33 s apart, and 2 single taps in `Rotating_Y_4`).

Overall: **96.2 % recall on evaluable recordings, 10 false events across 605 recordings.**
The C library produces exactly the same events, at exactly the same sample, as the Python model on all 605 files
(619 events, 0 differences).

¹ *Evaluable* = the recording contains the steady/rest period that must precede the gesture. 10 flip‑over,
5 quarter‑flip and 9 liftoff recordings start with the device already moving, so there is no "before" pose to
compare with. This is a data‑collection issue (§3.3), not a detector miss.

---

## 2. Critical finding: the sensor is not in the configured range

| | README / firmware | Measured in the data |
|---|---|---|
| Accelerometer | ±8 g (4096 LSB/g) | **±2 g (16384 LSB/g)**, clips at ±2.000 g |
| Gyroscope | ±2000 dps | **±250 dps (131 LSB/dps)**, clips at ±250.1 dps |

Evidence: the median raw/scaled ratio over all samples is 16380 LSB/g and 131.0 LSB/dps. The driver reads
`ACCEL_CONFIG`/`GYRO_CONFIG` back on every sample to choose the scale factor, so the registers really hold
the power‑on default (0). `i2c_sensor_mpu6050_init()` writes the range **before** `mpu6050_wake_up()` and ignores
both return codes. The `ACCE_FS_8G` call has been in the firmware since 2026‑12‑03, before the data was recorded.

Consequences visible in the data (`fig_saturation.png`):
- **Shake**: 19 % of samples clip the accelerometer.
- **Yaw / flip / rotate**: 11–15 % of samples clip the gyro. Real flip rates reach ~360 dps, so any
  gyro‑integrated angle is underestimated. This is why the flip detectors compare gravity directions
  instead of integrating the gyro.
- **Taps**: 69 samples clip at 2 g.

**Fix (recommended before collecting more data):** call `mpu6050_wake_up()` first, then `mpu6050_config()`,
check both `esp_err_t`, and read the two registers back. ⚠ `lib/espressif__mpu6050/mpu6050.c` has a local
edit: the 2000 dps sensitivity was changed from **16.4 to 8.2**. Once the range is actually applied, that
edit will make every gyro reading **2× too small**. Restore 16.4.

All detector thresholds are in physical units (g, dps), so they keep working after the fix. Saturation‑related
limits (e.g. `TW_PEAK` 170 dps, `QFLIP_MIN_PEAK_W` 180 dps) were chosen below the old 250 dps clip, and should
be revisited with unclipped data.

---

## 3. Gaps, inconsistencies and anomalies

### 3.1 README / label inconsistencies
| Dataset | Problem |
|---|---|
| `Yaw_Y` | Title says **"Yaw Negative Y"**, but gravity is on **+Y** (matches the folder name). |
| `Yaw_Z` | Title says **"Yaw Negative Z"**, but gravity is on **+Z** (matches the folder name). |
| `Yaw_neg_Z` | Title and description say **"Negative X"**, but gravity is on **−Z** (copy‑paste of `Yaw_neg_X`). |
| `Rotating_X/Y/Z` | Measured rotation axes are **Y, Z, X** respectively (≥ 0.90 of gyro energy on that axis in every file). Either the labels are cyclically shifted or the enclosure's "X/Y/Z" markings differ from the sensor frame. The `Stationary_*` / `Holding_*` labels do match the sensor frame, so the two sets of labels disagree. |
| `Single_Tap` | Description says "while **double tapping** the device". |
| All | README says ±8 g / ±2000 dps; the data is ±2 g / ±250 dps (§2). |
| `walking` | Says "no intentional rotation", but **every** walking file contains a 120–150° body turn (~5–6 s in, peak 140–164 dps about gravity). The walker turned around. That is real yaw, and it is the hardest negative for the twist detector. |

### 3.2 Logging / firmware gaps
- `seq` is empty in all 605 files (the logger was run without `--seq` and the firmware sends no sequence number), so packet loss can't be detected from the log. Timing shows **no** loss anyway: Δts = 30.00 ms (29.76–30.24 ms), no gaps, every BLE packet carries 4 samples.
- Raw (`rax…`) and scaled (`ax…`) columns come from **separate I2C reads** (`mpu6050_get_acce` then `mpu6050_get_raw_acce`), so they are from different instants: only 2.1 % of rows satisfy `ax == rax/16384`. Use one burst read per sample and derive the scaled values from it. That also cuts five I2C transactions per sample down to one.
- `host_time` is per BLE packet, with ~0.15 s jitter. Use `ts` (device µs) for all timing. Device and host clocks agree to 54 ppm.
- No digital low‑pass filter is configured (DLPF default ≈ 260 Hz), yet the signal is sampled at only 33 Hz. That causes **aliasing**: tap impulses (≈ 5–15 ms) show up in only 1–2 samples, with an amplitude that depends on where the sample lands. 19 % of single taps have a jerk peak < 0.5 g and a few may be missed entirely.
- The firmware build used for logging also ran `ProcessMpuFrame()`. Its gravity gate (`0.95 < |a| < 1.05` on **uncalibrated** data) always rejects the device lying face down (|a| = 1.084 g on −Z) and is marginal on +X (1.050 g). Its `TWIST_THR` (1.1 dps) is below the uncorrected gyro bias (1.34 dps on X), so the twist angle drifts while the device is still. The new library fixes both: it calibrates first and removes the bias.

### 3.3 Collection‑protocol gaps
- **Recordings start mid‑gesture.** Only 1.2–2.2 s passed between consecutive recordings. Counting files where the device is moving (> 15 dps) at t = 0: 45/100 single tap, 32/100 double tap, 45/100 shake, 13/25 flip over, 8/25 quarter flip, 3/25 liftoff. A further 6 liftoff files never show a ≥ 0.45 s rest before the lift. Use a ≥ 1 s settle period before each gesture.
- **Fixed windows, no event labels.** Gesture start/end times are not recorded. All labels in this analysis come from activity segmentation. A key‑press marker in the logger would make evaluation much stronger.
- **Short windows** (3.1 s) for taps, shake and flips. Some gestures are cut off at the end.
- **Small gesture sets:** 25 recordings each for flip over, quarter flip and liftoff; 10 per yaw orientation. Thresholds for these have the least statistical support.
- **One session, one user, one device.** No temperature variation (gyro bias was stable to 0.02 dps), no second person, no second unit.
- **Missing negatives** that the detectors are likely to see in use: taps/knocks on the table the device lies on, setting the device down, sliding it across a table, carrying it in a bag or pocket, running, stairs, vehicle vibration, dropping. There is also no "put down" or "landing" counterpart to liftoff.
- **Taps are all handheld.** There are no taps on a device resting on a surface, so tap‑on‑table behaviour (and its interaction with liftoff) is untested.

### 3.4 Anomalous recordings
| File | Anomaly |
|---|---|
| `Stationary_X_1` | Disturbed: motion at samples 107–121 (peak 19 dps). Excluded from calibration. |
| `Stationary_Y_2` | Disturbed: motion at samples 3–33 (peak 39 dps). Excluded from calibration. |
| `Holding_Z_2` | Two distinct knocks 0.33 s apart (jerk 0.46 / 0.34 g). This is the double tap the detector reports. |
| `Holding_X_1`, `Holding_neg_Z_1` | Orientation offset from the rest of the set (az −0.168 vs −0.064 median, ax −0.149 vs −0.064). |
| `Single_Tap_81` | Device is rotated 74° after the tap (reported as quarter flip). |
| `flip_over_17` | Only 119° pose change (incomplete flip; all others are 152–180°). |
| `Rotating_Y_4` | Isolated bumps during a slow rotation (detected as two single taps). |
| `Stationary_X/Z/neg_Z` | Surface or mounting not level: gravity is 10–11° off the nominal axis (2° for ±Y). |

---

## 4. Calibration

**Accelerometer** — ellipsoid (offset + per‑axis scale) least‑squares fit on 58 undisturbed stationary files:

| | X | Y | Z |
|---|---|---|---|
| offset (g) | +0.0371 | −0.0176 | −0.0676 |
| scale | 0.9991 | 0.9962 | 1.0197 |

|g| error drops from up to 8.5 % (0.958–1.084 g depending on the face) to **0.12 %**. Validated on the independent
`Holding_*` data: |g| = 0.996–1.003 after calibration. A full 3×3 fit gives no further improvement, so
cross‑axis terms are negligible.

**Gyro bias** (deg/s): **−1.336, +0.585, −0.484**, identical across files to ±0.02 dps. The library also
refines it online whenever the device is resting (`GD_BIAS_ONLINE_K`).

**Noise at rest:** gyro 0.17 dps rms (3‑axis), accelerometer 6.6 mg rms.

**Rest vs. handheld.** The gyro **standard deviation** over 0.45 s separates "lying on a surface" (max 0.23 dps)
from "held still in the hand" (min 0.27 dps): **100 % / 0 %** on 18 k windows. It is bias‑independent, so it is
robust to bias drift. Accel std alone does not separate the two (overlapping 6–10 mg). This is the rest
detector used by liftoff.

---

## 5. Trends and insights per gesture

| Gesture | Signature in the data | Key numbers |
|---|---|---|
| **Single tap** | 1–2 sample spike in **jerk** \|a[n]−a[n−1]\| while the device is otherwise calm; small gyro kick | jerk peak median 0.93 g (10th pct 0.41 g); gyro before tap median 9 dps |
| **Double tap** | Two such spikes | interval median **0.30 s** (5–95 %: 0.18–0.36 s); 2nd tap often weaker (ratio median 0.47, 5th pct 0.18) |
| **Shake** | Large periodic accel reversals, both sensors saturated | ~4–5 Hz motion (\|a\| peaks at 8–9 Hz because \|a\| rectifies); 3rd‑largest jerk ≥ 2.5 g in 90 % of shakes vs ≤ 1.24 g in every other recording |
| **Flip over** | Gravity direction changes ~180°, gyro saturated for 0.3–0.8 s | pose change 152–180° (one 119°), peak ≥ 252 dps, 0.8–2.8 s |
| **Quarter flip** | Gravity direction changes ~90° | pose change 85–101°, peak 197–314 dps, 0.5–2.2 s |
| **Liftoff** | Rest → upward push (specific force along "up" 1.29–1.55 g) → dip to 0.6–0.8 g at the top → handheld tremor | rotation ≤ 176 dps; some liftoffs tilt the device by up to 75° |
| **Twist (yaw)** | Rotation **about gravity** (twist share Σ(ω·ĝ)²/Σ\|ω\|² ≈ 0.88) | strokes median 146°, peak 250 dps (clipped); Rotating datasets have share ≈ 0.04 |
| **Walking** (negative) | \|a\| peaks 1.4–1.6 g at ~2 Hz steps; weak 0.3–0.55 g jerk "taps"; one body turn per file | turn up to 151° at ≤ 164 dps peak, twist share 0.97 |

Insights that shaped the algorithms:
1. **Context beats amplitude for taps.** Yaw, rotation, flips and walking all produce jerk peaks as large as taps
   (up to 1.9 g). A tap is distinguished by *calm before and after*: the decision tree split first on mean |ω|
   before the impulse (≤ 50 dps), then after it (≤ 65 dps). See `fig_tap_context.png`. Walking steps fail on
   **|a| variability over the previous 0.9 s** (taps ≤ 0.05 g, walking ≥ 0.13 g).
2. **Sequence matters more than shape for single vs. double tap.** A window classifier confuses them (82 %
   F1), while the state machine, using the interval and refractory logic, gets 93–94 %. Two refinements came
   from the failures: the hand recoils ~0.12 s after a tap (hence a 0.15 s refractory), and a liftoff is a
   *sustained* low‑jerk push (|a| > 1.3 g for ≥ 2 samples), not a spike.
3. **Use pose change, not gyro integration, for flips.** The gyro clips, and the steady‑pose comparison is
   exact. Flip over and quarter flip are separated by a 40° gap (`fig_pose_change.png`).
4. **Twist must be measured about gravity**, not about a body axis (`Yaw_random_orient` works the same as the
   axis‑aligned sets). The only real confuser is turning one's body while walking. Peak rate (170 dps)
   separates them (`fig_twist_strokes.png`), at the cost of not reporting slow twists. This is the most
   sensitive parameter: at 136 dps, false events rise from 10 to 19.

---

## 6. Machine‑learning analysis

Two models were trained. Both use cross‑validation **grouped by recording**, so no recording appears in both
train and test.

1. **Random forest (11 classes, 845 windows, 2 s each, 20 rotation‑invariant features)**: accuracy **94.3 %**.
   The most important features were mean |ω|, pose change, integrated twist, gyro std, |ω| std and peak, twist
   share, 3rd jerk peak, and |a| std. The only systematic confusions are single ↔ double tap and walking ↔ liftoff.
   This confirms the classes are separable with simple features, and it picked the feature set used on device.
   A depth‑6 decision tree reaches only 74 %, so one global tree is not a good embedded model.
2. **Tap‑impulse decision tree** on 3024 jerk‑peak candidates: CV 288/295 taps found with 128 false candidates.
   The tree supplied the context thresholds (≈ 50 / 65 dps). The remaining false candidates are removed by the
   sequence rules (isolation, single/double windows, shake lockout).

The deployed model is a set of **per‑gesture state machines whose thresholds were learned from these
analyses** (percentile margins and tree splits), not the forest itself. That keeps it explainable, at
~2.8 KB RAM and a few hundred FLOPs per sample, with each gesture independently tunable. The sensitivity
sweep (`analysis_out/sensitivity.csv`) shows every threshold except `TW_PEAK` on a plateau: ±20 % changes
recall by ≤ 1.5 points.

---

## 7. Detection algorithm

### 7.1 Front end (`gesture_common.c`), every sample
1. **Calibrate:** `a = (a_raw − OFF) / SCALE`, `ω = ω_raw − bias`.
2. **Features:** |a|, |ω|, jerk `‖a[n] − a[n−1]‖`.
3. **Gravity estimate ĝ** (complementary filter): `ĝ ← normalize(ĝ − (ω·dt) × ĝ)`, then blend 5 % toward
   `a/|a|` when `||a|−1| < 0.2 g`. Twist rate `τ = ω·ĝ`.
4. **Rest:** gyro std < 0.25 dps **and** accel std < 0.015 g over 15 samples. While resting, the "up" vector
   is updated and the gyro bias is refined.
5. **Steady:** |ω| < 30 dps and ||a|−1| < 0.1 g for 8 consecutive samples. Steady pose = mean accel direction.
6. **Tap impulse** (evaluated 5 samples late so the post‑window is known): jerk local max ≥ 0.30 g, ≥ 5 samples
   after the previous one.
   - `valid` = mean |ω| over [p+2, p+5] ≤ 65 dps **and not** a push (jerk < 0.6 g with |a|[p+1] − 1 ≥ 0.30 and |a|[p+2] − 1 ≥ 0.20).
   - `quiet` = `valid` **and** mean |ω| over [p−10, p−2] ≤ 50 dps **and** std(|a|) over [p−31, p−2] ≤ 0.08 g.
7. **Shake peaks:** jerk local maxima ≥ 1.5 g, ≥ 2 samples apart, counted over the last 33 samples.

### 7.2 Gesture state machines
| Module | Algorithm | Latency |
|---|---|---|
| `gesture_single_tap` | `quiet` impulse with no impulse in the previous 0.6 s → pending; any impulse within 0.6 s cancels it; otherwise report | ≈ 0.75 s after the tap |
| `gesture_double_tap` | `quiet` + isolated impulse → FIRST; `valid` impulse 5–20 samples later → SECOND; no 3rd impulse for 12 samples → report | ≈ 0.5 s after the 2nd tap |
| `gesture_shake` | ≥ 4 shake peaks in 1.0 s → report; stays active until calm (\|ω\| < 60 dps, jerk < 0.5 g) for 0.45 s | 0.3–0.5 s after onset |
| `gesture_flip_over` | steady pose → movement (\|ω\| ≥ 60 dps, ≤ 2.5 s) → steady pose; angle ≥ 140° and peak ≥ 150 dps | 0.24 s after settling |
| `gesture_quarter_flip` | same pose tracker; 65° ≤ angle ≤ 125° and peak ≥ 180 dps | 0.24 s after settling |
| `gesture_liftoff` | rest → rest ends → within 0.8 s, a·û ≥ 1.15 g → no return to rest for 0.45 s → report (return to rest = bump; timeout = slide) | ≈ 0.45 s after the push |
| `gesture_twist` | stroke = run of \|τ\| ≥ 40 dps with one sign; report once per stroke when angle ≥ 60°, peak ≥ 170 dps and twist share ≥ 0.6. Sign → CW/CCW. Also exposes a continuous signed twist angle for the LED colour wheel | as soon as 60° is reached (median 0.6 s) |

### 7.3 Arbitration (`gesture_engine.c`)
- **Shake wins:** while a shake is active, every other detector is reset, and liftoff waits for the next rest.
- **Liftoff, flip over and quarter flip cancel any pending tap.** The handling impulse of those movements is not a tap.
- A bitmask (`gesture_engine_set_enabled`) filters which events are reported. Detectors keep running, so the arbitration does not change.

### 7.4 Parameters
All parameters are in `lib/gesture_detect/gesture_config.h`, mirrored in `PARAMS` in `client/gesture_model.py`.
Sample counts assume 33.3 Hz. Scale every `_N`/window value if `MPU_REF` changes.

---

## 8. Firmware integration

PlatformIO's library finder builds `lib/gesture_detect` as soon as a source file includes its header.
In `MpuTask` (`src/main.c`), the snippet below replaces the `ProcessMpuFrame` call. `main.c` was **not modified**.

```c
#include "gesture_engine.h"

static gesture_engine_t s_gest;            // ~2.8 KB, keep static (task stack is 4 KB)
gesture_engine_init(&s_gest, NULL);        // once, before the loop

// every sample, after mpu6050_get_acce / mpu6050_get_gyro:
float acc[3] = {acce.acce_x, acce.acce_y, acce.acce_z};
float gyr[3] = {gyro.gyro_x, gyro.gyro_y, gyro.gyro_z};
gesture_event_t ev[GESTURE_MAX_EVENTS];
uint8_t n = gesture_engine_update(&s_gest, esp_timer_get_time(), acc, gyr, ev);
for (uint8_t i = 0; i < n; i++)
    ESP_LOGI(TAG, "gesture: %s", gesture_event_name(ev[i]));
float tw = fmodf(gesture_twist_angle(&s_gest.twist), 360.0f);       // optional: LED colour wheel
rot.gangle = tw < 0.0f ? tw + 360.0f : tw;
```

---

## 9. Recommendations
1. **Fix the full‑scale configuration** and restore the 16.4 LSB/dps constant (§2). Then re‑record at least the shake, flip, quarter‑flip and yaw sets.
2. **Read the IMU once per sample** (burst read of 14 bytes). Log a sequence number. Enable the DLPF (`CONFIG` = 3, 44 Hz) or, better for taps, sample at ≥ 100 Hz internally and decimate. Alternatively, use the MPU6050 motion interrupt for tap onset.
3. **Collection protocol:** ≥ 1 s of stillness before each gesture, a key‑press event marker, 5 s windows, more users and a second unit. Record the missing negatives listed in §3.3, especially table knocks, put‑down, carry and walking with turns.
4. **Fix the README errors** (`Yaw_Y`, `Yaw_Z`, `Yaw_neg_Z`, `Single_Tap`, `Rotating_*` axes, range).
5. After re‑recording, re‑run `gesture_analysis.py`. Update `gesture_config.h` and `PARAMS` together, and keep the C‑parity check at 0 differences.
