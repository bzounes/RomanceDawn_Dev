//
// gesture_liftoff.h
// Liftoff: the device is picked up from a surface.
//
// Algorithm
//   WAIT_REST : until the front end reports "rest" (gyro std < 0.25 dps and
//               accel std < 0.015 g over 0.45 s; bias independent, separates
//               table vs. hand 100 % / 0 % on the calibration data).
//   REST      : keep the resting "up" direction u (mean accel direction).
//   LIFTING   : rest ended; within 0.8 s the specific force along u must
//               exceed 1 + 0.15 g (the upward push).  Back to rest -> REST
//               (bump / tap on the table); timeout -> MOVED (slide, etc).
//   CONFIRM   : must not return to rest for 0.45 s -> report LIFTOFF.
//   MOVED     : wait for the next rest.
//   Characterization: push peak 1.29-1.55 g along u, |a| dips to 0.6-0.8 g
//   at the top, rotation <= 176 dps.
//   Latency: ~0.5 s after the lift starts.
//

#ifndef GESTURE_LIFTOFF_H
#define GESTURE_LIFTOFF_H

#include "gesture_common.h"

typedef struct
{
    uint8_t state;
    float up[3];
    int32_t t0;
} gesture_liftoff_t;

void gesture_liftoff_init(gesture_liftoff_t *lo);
void gesture_liftoff_reset(gesture_liftoff_t *lo);
// Abort any lift in progress and wait for the next rest (used during a shake)
void gesture_liftoff_abort(gesture_liftoff_t *lo);
gesture_event_t gesture_liftoff_update(gesture_liftoff_t *lo, const gesture_frame_t *f);

#endif // GESTURE_LIFTOFF_H
