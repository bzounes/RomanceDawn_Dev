# Release frequency summary

**Recommendation: MPU task at 200 Hz (5 ms), LED task at 50 Hz (20 ms).**
All three LED rates met their deadlines. 50 Hz has the most time to spare and the lowest load. Power is about the same at every rate.

Source: 7 patterns at each LED rate, MPU at 200 Hz, about 220 / 160 / 230 one-second windows at 50 / 67 / 100 Hz.
The device was mostly still, with a few stray taps. "67 Hz" is a 15 ms period (66.7 Hz).

## Results by LED rate

| | 50 Hz | 67 Hz | 100 Hz |
|---|---|---|---|
| LED deadline | 20 ms | 15 ms | 10 ms |
| Worst LED completion (Solar) | 10.92 ms (55%) | 9.21 ms (61%) | 6.72 ms (67%) |
| LED time to spare | 9.1 ms | 5.8 ms | 3.3 ms |
| Worst MPU completion (5 ms deadline) | 1.63 ms (33%) | 1.55 ms (31%) | 1.53 ms (31%) |
| Core 1 load, average of patterns | 33% | 35% | 38% |
| Core 1 load, heaviest pattern (Solar) | 50% | 52% | 54% |
| Mean sum(C/T), heaviest pattern | 75% | 83% | 89% |
| Max sum(C/T), heaviest pattern | 84% | 88% | 94% |
| Missed releases during the traces | 0 | 0 | 0 (see note) |
| Queue full / read errors | 0 / 0 | 0 / 0 | 0 / 0 |

Note: the 100 Hz counters already read mpu=107, led=3 in the first window, 7 s after boot, and never rose.
107 releases is about 535 ms, close to one 500 ms sensor retry at startup. That cause is not confirmed.

## Results by pattern

Load is measured CPU use of core 1. Max C/T is the highest one-second sum(C/T).

| Pattern | Load 50 | Load 67 | Load 100 | Max C/T 50 | Max C/T 67 | Max C/T 100 | Worst LED 50 | Worst LED 67 | Worst LED 100 |
|---|---|---|---|---|---|---|---|---|---|
| Full | 17% | 17% | 19% | 41% | 45% | 58% | 3.37 ms | 3.40 ms | 3.38 ms |
| Fire | 38% | 39% | 41% | 77% | 75% | 90% | 8.84 ms | 6.73 ms | 6.01 ms |
| Rotation | 18% | 20% | 23% | 45% | 50% | 65% | 3.75 ms | 3.72 ms | 3.83 ms |
| Snow | 47% | 48% | 50% | 78% | 84% | 92% | 10.84 ms | 9.09 ms | 6.62 ms |
| Sparkle | 25% | 29% | 37% | 52% | 62% | 79% | 5.33 ms | 5.34 ms | 5.38 ms |
| Solar | 50% | 52% | 54% | 84% | 88% | 94% | 10.92 ms | 9.21 ms | 6.72 ms |
| LogPose | 37% | 39% | 41% | 67% | 69% | 79% | 7.92 ms | 6.39 ms | 5.40 ms |

## Is it schedulable?

- **sum(C/T) overstates CPU use.** C is release-to-completion time, so it includes I2C and LED transfer waits, and LED time also includes MPU interruptions. Measured load never passed 55%.
- **78% is not a hard limit here.** It is the general rate-monotonic bound for three tasks with any periods. These periods divide evenly (5 and 20, 15 or 10 ms) and the faster tasks have higher priority, so the bound is 100%. The highest sum(C/T), 94%, is below it.
- **Against a strict 78% anyway:** no rate passes for every pattern on max sum(C/T). On mean sum(C/T), only 50 Hz does.

## Power estimate

Calculated, not measured. At 5 V, default brightness (0.15), averaged over the 7 patterns:

| | 50 Hz | 67 Hz | 100 Hz |
|---|---|---|---|
| ESP32 at 160 MHz | 29.8 mA | 30.0 mA | 30.2 mA |
| MPU6050 + BLE advertising | ~5 mA | ~5 mA | ~5 mA |
| LED driver chips, 60 x 0.6-1 mA | 36-60 mA | 36-60 mA | 36-60 mA |
| LED light | 80-117 mA | 80-117 mA | 80-117 mA |
| **Total** | **~0.75-1.06 W** | **~0.75-1.06 W** | **~0.76-1.06 W** |

- Going from 50 to 100 Hz adds about 0.4 mA (2 mW), roughly 0.2%.
- LED light by pattern: Sparkle 10-14 mA, LogPose 27-40, Snow 37-54, Full 107-156, Solar 117-171, Fire 131-191, Rotation 132-192.
- ESP32: 27 mA idle to 44 mA with both cores busy (datasheet range), scaled by core 1 load. Core 0 load is not included.
- LED light: average pixel values from the pattern simulator, at 12-17.5 mA per color channel. They were the same at all three rates.
- To replace these with real numbers, put a USB or bench meter in the 5 V line. Expect the rate difference to be too small to see.

## Limits of this data

- Twists, shakes and an active BLE connection were not tested at these rates.
- The serial log dropped some characters. Damaged values were left out.
- These traces were taken before the LED task was changed to draw each pattern once per frame. Fire, Snow, Solar and LogPose should now be faster, so record them again.
