# Pattern simulator

Runs the real `LedTask()` from `src/main.c` on your computer and shows the result on a
3D globe in the browser. No ESP32 needed.

You need Python 3 and a C compiler (gcc or clang). There are no Python packages to install.

```
python sim/simulate.py --list
python sim/simulate.py log_pose --open
python sim/simulate.py log_pose --motion "still 3, yaw 360 4, tap, still 2" --open
python sim/simulate.py fire --motion data/Active/Free_Rotate/Free_Rotate_1.csv --open
```

Pages are saved to `sim/out/`. Each is a single file that works offline. Drag to look around,
press space to pause.

## Motion

Either a recording from `data/Active`, or steps separated by commas:

| Step | Meaning |
|---|---|
| `still 2` | rest for 2 seconds |
| `yaw 360 4` | twist 360 degrees in 4 seconds. The time is optional |
| `pitch 90`, `roll -45` | tip the globe, same format as yaw |
| `tap`, `doubletap` | same as on the globe: lock or unlock, next twist mode (ignored while locked) |
| `shake` | next pattern, unless locked |

Taps and shakes go through the real gesture detector. The script prints what was detected and
warns when a scripted gesture was missed. The detector ignores the first 0.3 seconds, so start
with a `still`. Scripted motion has the offsets of the real sensor added, because the firmware
corrects for them (`GP_CAL_*` in `lib/gestures/gestures_params.h`).

Example: a one minute Log Pose voyage. Two double taps reach tempo mode, then a twist shortens it:

```
python sim/simulate.py log_pose --motion "still 1, doubletap, doubletap, yaw -360 4, still 120" --open
```

## Options

- `--seed 2` different random sparkles. The same seed always gives the same run
- `--up 1,0,0` which globe axis points up at the start
- `--ideal` no sensor noise in scripted motion
- `--log` show the firmware's `ESP_LOG` output
- `--no-checks` build without memory checks

## New patterns

Nothing to register: names come from `patt_arr` in `src/main.c`. If a pattern uses an ESP-IDF
function the simulator does not know, the build fails and names it. Add the function to
`esp_stub.h` and `host.c`, or a new header to `STUB_HEADERS` in `simulate.py`.

Out of bounds reads and similar mistakes are reported as `runtime error` with the line number.

## Limits

- Colors are an estimate of how LEDs look through a diffuser. Judge final colors on the globe.
- It does not measure speed, so a pattern can run here and still be too slow for the ESP32.
- Recordings replay at their own rate. The gesture detector expects 200 Hz, so use `data/Active`.
  It does not work on the 33 Hz recordings in `data/Archive`. How the globe was held in a recording is estimated from its sensor data.
- `host.c` copies the short loop in `MpuTask()` that feeds the gesture engine. Update it if that changes.
