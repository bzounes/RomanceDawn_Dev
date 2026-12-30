# Gesture data analysis, 200 Hz recordings

789 recordings, 23 sets, recorded 2026-12-29 and 12-30. Everything here can be regenerated with
`client/gesture_analysis.py`.

## Findings that need action

1. **The sensor often ran at the wrong range.** The READMEs say +/- 8 g and +/- 2000 dps. That is only true
   for `Stationary`, `Double_Tap_Pilot`, `LED_Map_1` and `LED_Map_2`. All other sets ran at +/- 2 g and
   +/- 250 dps, the MPU6050 power-on defaults. It changes only at restarts: 3 of 5 came up wrong. The low-pass
   filter setting was probably lost too, since those recordings have more noise above 80 Hz.
   `ax`..`gz` are still scaled correctly, because the driver reads the range back, but strong motion is cut off.
   `i2c_sensor_mpu6050_config()` now wakes the sensor first, checks the ranges and retries.
   The likely cause is writing settings before the sensor has finished powering up. That is not confirmed.
2. **CW and CCW were swapped in the firmware.** `Twist_*_CW` recordings were logged as CCW 90% of the time and
   the other way round. Positive rotation about "up" is counter-clockwise seen from above. Fixed in
   `gesture_pos_update()`. The sign of the angle that drives color and tempo is unchanged.
3. **The LED map is one entry short.** `LED_GRAVITY` has 60 rows for `MAX_LED` 61, so LED 61 is (0, 0, 0). The new
   passes match the old table shifted by one from LED 3 on, so the added LED appears to be number 2, not 61.
   `led_map.csv` has a new map, averaged from `LED_Map_1` and `LED_Map_2`. The firmware table was **not** changed.
   Please confirm the LED order first.

## Results

A recording counts as correct when exactly the right gesture was reported and nothing else. "Before" is what the
firmware logged while recording. "After" is cross-validated: every recording was scored by models that never saw it.
`Double_Tap_Pilot` was never trained on at all, and is the only tap set at the intended range.

| Set | Before | After | What still goes wrong |
|---|---|---|---|
| Single tap | 26 / 30 | 30 / 30 | |
| Double tap | 109 / 150 | 146 / 150 | 72 and 149: taps 1085 and 515 ms apart. 12: weak second tap. 43: an extra knock earlier |
| Double tap pilot | 13 / 20 | 19 / 20 | 2: weakest second tap of all |
| Slow twist | 0 / 60 | 60 / 60 | |
| Fast twist | 0 / 60 | 59 / 60 | CCW 15 also reports a shake |
| Gentle shake | 0 / 30 | 30 / 30 | |
| Hard shake | 9 of 30 detected | 29 / 30 | 2: a tap is reported before the shake |
| False taps: table knock | 20 in 20 | 1 in 20 | |
| False taps: set down | 28 in 30 | 2 in 30 | |
| False taps: squeeze, pick up | 17 in 60 | 0 in 60 | |
| Time reported as twist: walking | 91% | 0.5% | 2 false shakes in 5 minutes |
| Time reported as twist: curved translation | 86% | 0.7% | |
| Time reported as twist: free rotation | 93% | 8% | 6 of 10 recordings contain a false twist |

- For shakes, "after" also requires the right strength, gentle or hard.
- The decision thresholds were picked while looking at the cross-validated results, so expect live numbers to be a
  little worse. One person, one globe and one or two sessions cannot show how it works for others.
- The C code was run on all 789 recordings and gives the same events, at the same samples, as the Python script.

![False detections before and after](false_detections.png)

## How the gestures look

**Taps.** Jerk of 1.2 to 7 g per sample for 10 to 25 ms, with a rotation kick of typically 170 dps. The two taps
of a double tap are 306 ms apart (median, 95% within 370 ms). A table knock is just as sharp but barely rotates the
globe. Setting it down is just as sharp and does rotate it, but the globe was already moving.

![Tap features](tap_features.png)

**Twists.** Repeated strokes in one direction with short regrips. Slow twists are about 35 to 50 dps, fast ones
130 to 165 dps on average with peaks above 250.

**Curved translation.** The README says the orb was not rotated. It was: typically 120 to 170 degrees about vertical and back,
because it follows the arm. No detector can use the presence of rotation here. What differs is that an arm swing
is smoother and has more sideways acceleration.

**Shakes.** The globe rocks back and forth about a horizontal axis. Gentle is 3.1 to 4.0 Hz and hard 4.9 to 6.9 Hz,
with no overlap. Mean jerk separates them equally well (at most 0.39 against at least 0.49) and is cheaper.

**Squeezes.** No signature of their own: mostly weak handling noise, and a few loud clicks (5, 16, 17). The README
describes them as a source of false taps, so they are trained as "not a tap" and there is no squeeze gesture.

![Yaw patterns](yaw_patterns.png)

## Algorithm

```
sample -> gestures_motion   clip, calibrate, track "up" with gyro + accelerometer
       -> gestures_tap      jerk above 0.35 g: measure 140 ms before and 100 ms after, score with the tap model
            -> gestures_double_tap   two scored spikes 150 to 450 ms apart
            -> gestures_single_tap   one scored spike, 450 ms with no second one
       -> gestures_window   50 ms blocks
            -> gestures_shake        0.75 s window, shake model
            -> gestures_twist        1 s window, twist model
```

Each model is a logistic regression: `log-odds = bias + sum(weight * feature)`. For taps it was more accurate than a
decision tree (12 missed taps against 4) and a random forest (11 against 4). For twists gradient boosting was somewhat
better per window, but the 80 trees it needs are hard to inspect or tune, and most of the gap goes away once a
twist has to last three blocks. A deep network would need far more data than 789 recordings.

| Gesture | Features (ln = natural log) | Decision | Delay |
|---|---|---|---|
| Single tap | ln jerk peak, ln gyro peak, ln gyro before, ln jerk before, ln ringing | log-odds >= 0.5 and no second tap | 0.45 s |
| Double tap | the same, for each tap | each >= -2.5, together >= 0 | 0.1 s after the second tap |
| Shake | ln acceleration, ln gyro, net / total rotation, ln jerk | > 2 for 4 blocks, ends below -3. Hard when mean jerk > 0.44 | 0.5 s (median) |
| Twist | ln yaw rate, yaw in one direction, ln tilt rate, yaw share, ln acceleration, ln sideways acceleration, ln ripple, ln jerk, ln mean acceleration | > 2.5 for 3 blocks and > 8 dps, ends below -1.5 | 0.6 s from rest (median) |

- Weights and thresholds are in `lib/gestures/gestures_params.h`, generated by the `train` command.
- A shake cancels a waiting tap, and blocks taps and twists until 0.5 s after it ends.
- Input is clipped to +/- 2 g and +/- 250 dps because most training data was. The raw range should still be 8 g.
- Rotation during the first 0.6 s of a twist is not added to the angle.
- Memory: 1.6 KB, allocated once.

### Calibration

From 245 resting poses. The error of |a| at rest drops from 0.045 g to 0.001 g.

| | x | y | z |
|---|---|---|---|
| Accelerometer offset (g) | 0.0369 | -0.0183 | -0.0654 |
| Accelerometer scale | 1.0009 | 1.0039 | 0.9803 |
| Gyro offset (dps) | -1.47 | 0.57 | -0.565 |

These belong to this one sensor. With no calibration at all taps, shakes and fast twists hardly change, but slow twists
are active 56 to 64% of the recording instead of 74 to 76%
(the first second is always lost to filling the window). For another globe, record new resting poses and run
`calibrate`.

## Data problems

| Problem | Where | Effect |
|---|---|---|
| Clipped at +/- 2 g | hard shake 33% of samples, gentle shake 14%, most tap peaks | true tap and shake strength is unknown |
| Clipped at +/- 250 dps | fast twist 27 to 36%, hard shake 33%, free rotation 25% | twist angles measured here are too small |
| 36 samples lost, in groups of 4 (one BLE packet) | `Carrying_Pilot` 1 (gap 105 ms) and 4 (gap 45 ms) | none, gaps are skipped |
| `seq` is always empty | all | lost packets only show up as gaps in `ts` |
| `host_time` arrives in bursts, typically up to 95 ms late | all | use `ts`, which is steady: 5.0 ms, 4.3 to 5.7 |
| Only 2 s long, others 5 s | `Squeeze`, `Table_Knock` | too short to show a 1 s twist window well |
| Pass drifts 15 to 31 degrees from the other two around LEDs 26 to 45 | `LED_Map/LED_Map` | left out of `led_map.csv` |
| Not quite on axis | `X_Pos` 8, `X_Neg` 6.5, `Z_Neg` 5.5 degrees | none, the calibration does not need exact axes |
| Orb still being positioned | `Stationary`, the first 1 to 3 files | skipped automatically, as the README advises |
| Starts in the middle of handling | for example `Double_Tap` 11, `Single_Tap` 23, `Set_down` 4, `Pick_Up` 12 | extra spikes left out of tap training |
| README text | `Single_Tap` mentions double taps, `Curved_Translation` says no rotation | |

## Gaps

- **No labels inside the recordings.** What happened when was inferred from the set name, for example "the strongest spike
  is the tap". Orientation, held or on the stand, and strength are mentioned in the READMEs but not recorded per file.
- **Hardly any tap look-alikes at the intended range.** Knocks, set-downs, squeezes and pick-ups were only recorded
  at +/- 2 g. After the range fix, a few recordings of each would show whether rejection still holds.
- **Unequal amounts.** 170 double taps but 30 single taps and 20 knocks. One more error is 3 to 5 points.
- **Little everyday movement.** Five minutes of walking with some jogging, not marked which. No bag, car, stairs or
  passing it to someone else. False alarms per day cannot be estimated.
- **Missing cases.** Taps while walking or while twisting, triple taps, deliberate knocks in pairs, a twist of less
  than one stroke, and any second person or second globe.

## Next recordings, in order of value

1. Flash the range fix, run `python client/gesture_analysis.py quality` and check that `range_g` is 8.
2. 30 each of single tap, table knock and set down.
3. 20 minutes of ordinary handling and walking, with no gestures.
4. A second person doing every gesture 10 times.
5. Then `train`, and `evaluate --firmware`.
