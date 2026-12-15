//
// gesture_shake.h
// Shake: repeated large acceleration reversals.
//
// Algorithm
//   The front end counts jerk peaks >= GD_SHAKE_J (1.5 g) separated by at
//   least GD_SHAKE_REFRACT samples.  GD_SHAKE_COUNT (4) peaks inside a 1.0 s
//   window reports SHAKE.  The detector then stays "active" (the engine uses
//   this to suppress and reset every other detector) until the device has
//   been calm (|w| < 60 dps and jerk < 0.5 g) for 0.45 s.
//   Characterization: shakes oscillate at ~4-6 Hz and saturate the +/-2 g
//   accelerometer and +/-250 dps gyro; 3rd-largest jerk peak >= 2.5 g in 90 %
//   of samples vs <= 1.24 g for every non-shake recording.
//   Latency: ~0.3-0.5 s after the shaking starts.
//

#ifndef GESTURE_SHAKE_H
#define GESTURE_SHAKE_H

#include "gesture_common.h"

typedef struct
{
    bool active;
    int32_t calm;
} gesture_shake_t;

void gesture_shake_init(gesture_shake_t *sh);
gesture_event_t gesture_shake_update(gesture_shake_t *sh, const gesture_frame_t *f);
bool gesture_shake_is_active(const gesture_shake_t *sh);

#endif // GESTURE_SHAKE_H
