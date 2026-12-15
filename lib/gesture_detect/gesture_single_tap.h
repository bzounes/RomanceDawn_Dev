//
// gesture_single_tap.h
// Single tap: one isolated acceleration impulse while the device is otherwise
// calm, with no second impulse within GD_SINGLE_WAIT samples.
//
// Algorithm
//   1. Front end flags a jerk peak |a[n]-a[n-1]| >= GD_TAP_J_MIN as an impulse
//      (5-sample decision latency so the post-window is known).
//   2. The impulse must be "quiet": calm gyro before (mean |w| <= 50 dps) and
//      after (<= 65 dps), calm |a| over the previous 0.9 s (std <= 0.08 g),
//      not a sustained push (a lift), and no other impulse in the previous
//      0.6 s.
//   3. If no further impulse arrives within 0.6 s the tap is reported.
//      Any further impulse cancels it (double tap / handling / shake).
//   Latency: ~0.75 s after the tap (waits to rule out a double tap).
//

#ifndef GESTURE_SINGLE_TAP_H
#define GESTURE_SINGLE_TAP_H

#include "gesture_common.h"

typedef struct
{
    bool pending;
    int32_t t1;
    int32_t last_imp;
} gesture_single_tap_t;

void gesture_single_tap_init(gesture_single_tap_t *st);
void gesture_single_tap_reset(gesture_single_tap_t *st);
gesture_event_t gesture_single_tap_update(gesture_single_tap_t *st, const gesture_frame_t *f);

#endif // GESTURE_SINGLE_TAP_H
