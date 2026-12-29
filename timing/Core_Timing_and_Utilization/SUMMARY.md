# Release frequency summary

**Recommendation: MPU task at 200 Hz (5 ms), LED task at 66.7 Hz (15 ms).**
Every pattern met its deadlines while still, twisted and tapped, with no missed releases. The LED task always had at least 9.1 ms to spare, core 1 load stayed below 31%, and sum(C/T) stayed below 64%.

LogPose used to get slower after running for several minutes. That is fixed and verified on the device (see below).

Source: 7 patterns, each still / twist / taps, at both LED rates. About 520 one-second windows at 50 Hz and 575 at 66.7 Hz.
These traces were taken after the LED task was changed to draw each pattern once per frame. Earlier traces are in `archive/Attempt1`. The `LED_67Hz` folder is the 15 ms period.

## Results by LED rate

| | 50 Hz | 66.7 Hz |
|---|---|---|
| LED deadline | 20 ms | 15 ms |
| Worst LED completion | 9.84 ms, 49% (LogPose) | 5.87 ms, 39% (Snow) |
| Worst LED completion without LogPose | 5.55 ms, 28% (Solar) | 5.87 ms, 39% (Snow) |
| Least LED time to spare | 10.2 ms | 9.1 ms |
| Worst MPU completion (5 ms deadline) | 1.43 ms, 29% | 1.34 ms, 27% |
| Core 1 load, average | 25% (22% without LogPose) | 25% (24% without LogPose) |
| Core 1 load, highest window | 44% (LogPose) | 31% (LogPose) |
| Mean sum(C/T), average | 47% | 51% |
| Max sum(C/T), highest window | 75% (LogPose) | 63% (Snow) |
| Missed releases / queue full / read errors | 0 / 0 / 0 | 0 / 0 / 0 |

LogPose makes 50 Hz look worse than it is. For the other six patterns, 66.7 Hz costs about 2 points more load.

## Results by pattern

Load and worst LED completion are listed as still / twist / taps. Load is measured CPU use of core 1. Max C/T is the highest one-second sum(C/T) over all three conditions.

| Pattern | Load 50 (%) | Load 66.7 (%) | Worst LED 50 (ms) | Worst LED 66.7 (ms) | Max C/T 50 | Max C/T 66.7 |
|---|---|---|---|---|---|---|
| Full | 16 / 17 / 17 | 16 / 16 / 16 | 3.15 / 3.39 / 3.51 | 3.27 / 3.10 / 3.38 | 41% | 44% |
| Fire | 22 / 23 / 23 | 24 / 24 / 25 | 4.98 / 5.08 / 5.09 | 4.89 / 4.98 / 5.15 | 53% | 59% |
| Rotation | 18 / 18 / 18 | 19 / 19 / 19 | 3.59 / 3.62 / 3.76 | 3.79 / 3.79 / 3.80 | 46% | 51% |
| Snow | 24 / 25 / 25 | 27 / 29 / 28 | 5.28 / 5.33 / 5.33 | 5.32 / 5.87 / 5.33 | 52% | 63% |
| Sparkle | 25 / 25 / 25 | 28 / 28 / 28 | 5.30 / 5.36 / 5.41 | 5.34 / 5.34 / 5.37 | 53% | 61% |
| Solar | 26 / 26 / 25 | 29 / 29 / 28 | 5.45 / 5.47 / 5.55 | 5.57 / 5.55 / 5.54 | 55% | 63% |
| LogPose | 43 / 40 / 43 | 25 / 28 / 29 | 9.65 / 8.82 / 9.84 | 4.76 / 5.45 / 5.75 | 75% | 62% |

**Twists and taps cost very little.** Leaving out LogPose, they add at most 0.24 ms to the mean LED time and 1.7 points of load.

## LogPose slowdown

LogPose got slower the longer it ran: about 9 ms per frame in the 50 Hz traces, but 4.3-5.4 ms in the 66.7 Hz ones.
A longer LogPose run at 66.7 Hz (about 20 one-second windows, 10 minutes after boot) showed the same slowdown:

| LogPose at 66.7 Hz | Traces above | Long run, before the fix | Long run, after the fix |
|---|---|---|---|
| Time since boot | - | ~10.5 min | ~14.5 min |
| Mean LED completion | 4.3-5.4 ms | ~9.0 ms | ~5.1 ms |
| Worst LED completion (15 ms deadline) | 5.75 ms | 9.62 ms, 64% | 5.32 ms, 35% |
| Core 1 load | 25-31% | ~51% | 28% |
| Mean / max sum(C/T) | 55% / 62% | 82% / 90% | 55% / 59% |
| Missed releases | 0 | 0 | 0 |

- **Before the fix it still met every deadline**, but went over the 78% limit.
- **Cause:** the pattern's clock never reset, and `sinf()` gets much slower for inputs above about 201. The wave effect calls it twice per LED.
- **Fix:** the clock now wraps, so the largest input is about 116 however long it runs. In a 10 minute simulation the slow inputs went from 2.8 million to 0, and the colors match an exact clock to within 2 steps out of 255.
- **Verified:** the long run after the fix stayed under the 6 ms target.

## Is it schedulable?

- **Strict 78% limit:** both rates pass in every trace, on the mean and the max. Only the LogPose slowdown at 66.7 Hz, before its fix, went over.
- **Actual limit:** 100%, because the periods divide evenly (5 into 15 or 20 ms) and faster tasks have higher priority. 78% is the general bound for three tasks with any periods.
- **sum(C/T) overstates CPU use.** C is release-to-completion time, so it includes I2C and LED transfer waits, and LED time also includes MPU interruptions.

## Worst-case deadline check (MPU 200 Hz, LED 66.7 Hz)

This response-time analysis assumes every task takes its longest measured time at once, with all tasks released together.

| Task (highest priority first) | Longest time used | Period = deadline | Worst-case response |
|---|---|---|---|
| Scheduler | 0.05 ms (budget, not measured) | 5 ms | 0.05 ms |
| MPU | 1.63 ms (longest in any trace, including `archive`) | 5 ms | 1.68 ms |
| LED | 5.87 ms | 15 ms | **9.23 ms** |

LED response: 5.87 + 2 x (1.63 + 0.05) = 9.23 ms, because the MPU and scheduler run twice in that time.

- **Conservative:** the longest times already include hardware waits, and the LED time already includes MPU interruptions, so those are counted twice.
- **Margin:** every time could grow by 37%, or the LED time alone to 9.9 ms, and all deadlines would still be met.
- **What it depends on:** the longest times are measured, not guaranteed. New patterns or features need to be measured again.
- **Known exception:** if the sensor stops answering, an I2C transfer can wait up to 50 ms and a restart waits 500 ms, so the MPU task will miss releases. The LED task keeps running.

## Why 66.7 Hz over 50 Hz

- **Smoother and quicker:** 33% more frames. Worst time from a new sample to the LEDs is about 21 ms, against about 26 ms (one period plus the worst completion, without LogPose).
- **Cheap:** about 2 points more load, and no meaningful power difference.
- **Trade-off:** Rotation, Sparkle, Fire, Snow and Solar advance once per LED frame, so they run 1.33x faster than at 50 Hz. Retune their speeds if that looks wrong.

50 Hz is the fallback if later features need more CPU time.

## Effect of drawing once per frame

| Pattern | Load 50, before -> after | Load 66.7, before -> after | Worst LED 66.7, before -> after |
|---|---|---|---|
| Solar | 50% -> 26% | 52% -> 29% | 9.21 -> 5.57 ms |
| Snow | 47% -> 25% | 48% -> 28% | 9.09 -> 5.87 ms |
| Fire | 38% -> 23% | 39% -> 24% | 6.73 -> 5.15 ms |
| LogPose | 37% -> 42% (see above) | 39% -> 27% | 6.39 -> 5.75 ms |

## Power estimate

Calculated, not measured. At 5 V, default brightness (0.15), averaged over the 7 patterns, both rates come to **about 0.75-1.06 W**:

| | Both rates |
|---|---|
| ESP32 at 160 MHz | ~29 mA |
| MPU6050 + BLE advertising | ~5 mA |
| LED driver chips, 60 x 0.6-1 mA | 36-60 mA |
| LED light | 80-117 mA |

- Going from 50 to 66.7 Hz adds about 0.2 mA (1 mW), too small to matter.
- ESP32: 27 mA idle to 44 mA with both cores busy (datasheet range), scaled by core 1 load. Core 0 load is not included.
- LED light: average pixel values from the pattern simulator, at 12-17.5 mA per color channel. It does not depend on the LED rate.

## Limits of this data

- Shakes and an active BLE connection were not part of these tests.
- Gestures are not logged, so the traces cannot show how many taps or twists were detected.
- The serial log dropped some characters. Damaged values were left out.
- Tap and shake thresholds are still to be tuned for 200 Hz.
