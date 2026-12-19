# Collecting 50 Hz gesture data

The datasets in `data/` were recorded at 33.3 Hz on Dec 14, before the Dec 16
MPU6050 driver fix. The raw values show the sensor was really at ±2 g and
±250 dps, not the ±8 g / ±2000 dps the READMEs list. At rest the raw accel
magnitude is about 16384 counts. Strong taps clip at 2 g per axis, and fast
twists clip at about 250 dps. The tap/shake thresholds were tuned on that data.
Re-record at the current 50 Hz rate and confirm them with `gesture_sim.py`.

## Setup

1. In `src/main.c` set `#define IMU_STREAM 1` and flash. Each sample now also
   carries the gesture the firmware reported (the `gest` column). You can then
   compare the device's output with the simulator on the same recording.
2. Check the full-scale range in the first recording. With the device lying
   still, `sqrt(rax²+ray²+raz²)` should be about **4096** for ±8 g. If it is
   about 16384, the range setting is still not reaching the sensor.
   `i2c_sensor_mpu6050_init` ignores the return value of `mpu6050_config`. It
   also writes the config before `mpu6050_wake_up`, so try waking the sensor
   first.
3. Record each set with the structured test mode:

   ```
   python ble_imu_reader.py --name <device> --test Single_Tap_50hz --ntest 50 --tlen 4 --dlen 3
   ```

   The script makes `data/<test>/`. Add a `README.txt` like the existing ones,
   with `Sample Rate: 50 Hz`. The client prints the measured rate after each
   test.

## Per-recording protocol

- Hold still for about **1 s** after "Test N starting now", then do the gesture
  once, then hold still until the test ends. The detector needs a short quiet
  stretch before a tap, and it reports a single tap 0.5 s after it, once no
  second tap can follow. A gesture in the first ~0.3 s of a file is not
  detected.
- Use one gesture per file. Folder names starting with `Single_Tap`,
  `Double_Tap` or `Shake` count as positives in `gesture_sim.py`. Every other
  folder is a negative, which should produce no events.

## What to record (suggested counts)

Positives (vary orientation, tap location, finger vs. fingernail):

| Folder | n | Notes |
|---|---|---|
| `Single_Tap_50hz` | 50 | mix of strengths, including deliberately **soft** taps |
| `Single_Tap_hand_50hz` | 30 | device held in the hand rather than on a table |
| `Double_Tap_50hz` | 50 | normal cadence |
| `Double_Tap_slow_50hz` | 30 | deliberately slow (~0.4–0.6 s apart): this sets `IMP_TAP_GAP_US` |
| `Double_Tap_weak2nd_50hz` | 30 | strong first tap, weak second tap (the common failure before) |
| `Shake_50hz` | 50 | include **short** shakes (2–3 strokes) as well as vigorous ones |

Negatives. These are the hardest cases, so they matter most:

| Folder | n | Notes |
|---|---|---|
| `Twist_then_still_50hz` | 30 | twist, then stop sharply (the stop jolts like a tap) |
| `Set_down_50hz` | 30 | put the device down on a table, from gentle to firm |
| `Liftoff_50hz` | 30 | pick it up (5 of the 25 existing files gave a false tap) |
| `Quarter_flip_50hz` | 25 | (2 of 25 existing gave a false tap) |
| `Walking_50hz` | 20 | 10 s recordings (`--tlen 10`); footsteps look like taps |
| `Table_bump_50hz` | 20 | bump or knock the *table* the device sits on |
| `Triple_Tap_50hz` | 20 | should report nothing (3+ taps are ignored) |

Combined flows (score these by hand with `-v`, since the folder rules can't
express them):

- `Twist_then_tap_50hz`: twist to a colour, pause, then single tap to lock.
  This is the main real use, and the tap should come out as SINGLE_TAP.
- `Free_use_50hz`: 60 s of normal use (`--tlen 60`), with a note of what you
  did. This gives a false-trigger rate per minute.

## Tuning

```
python gesture_sim.py data                       # score every folder
python gesture_sim.py data --fails               # list failing files
python gesture_sim.py data/Double_Tap_50hz/Double_Tap_50hz_7.csv -v   # trace decisions
python gesture_sim.py data --set IMP_TAP_THRESH=0.3 --set IMP_TAP_GAP_US=450000
```

`gesture_sim.py` mirrors `lib/gestures/gestures_impulse.c` exactly. On all 605
existing recordings the two give identical events. Copy any value you change
into the matching `#define` in `gestures_impulse.h`.

Things to look at first with 50 Hz data:

- **Tap spike height.** Jerk is `|a[n] - a[n-1]|`. A tap's spike should be
  similar at 50 Hz, but slow motion makes about 1/3 less jerk per sample at
  50 Hz than at 33 Hz. That leaves room to *lower* `IMP_TAP_THRESH` and
  `IMP_TAP_BG_RATIO`.
- **Clipping.** At ±8 g, hard taps no longer clip at 2 g, so spikes get larger.
  Noise per sample is still small, so this should only help.
- **Gyro gates** (`IMP_QUIET_GYRO`, `IMP_POST_GYRO`). The old data clipped at
  250 dps. Fast motion now reads higher, which also only helps rejection.
