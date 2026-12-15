//
// gesture_double_tap.h
// Double tap: two tap impulses 0.15 - 0.60 s apart, with no third impulse
// within 0.36 s of the second.
//
// Algorithm
//   IDLE   -> FIRST  on a "quiet" impulse (same rules as a single tap) that
//                    had no other impulse in the previous 0.6 s.
//   FIRST  -> SECOND on a "valid" impulse (calm gyro after it, not a push)
//                    GD_DOUBLE_DT_MIN..GD_DOUBLE_DT_MAX samples later; the
//                    pre-tap calm check is skipped because the first tap is
//                    inside that window.  Any other impulse or timeout -> IDLE.
//   SECOND -> report after GD_DOUBLE_GUARD samples without a third impulse
//                    (rejects shaking, walking and drumming).
//   Characterization: inter-tap interval median 0.30 s (5-95 %: 0.18-0.36 s).
//   Latency: ~0.5 s after the second tap.
//

#ifndef GESTURE_DOUBLE_TAP_H
#define GESTURE_DOUBLE_TAP_H

#include "gesture_common.h"

typedef struct
{
    uint8_t state;
    int32_t t1, t2;
    int32_t last_imp;
} gesture_double_tap_t;

void gesture_double_tap_init(gesture_double_tap_t *dt);
void gesture_double_tap_reset(gesture_double_tap_t *dt);
gesture_event_t gesture_double_tap_update(gesture_double_tap_t *dt, const gesture_frame_t *f);

#endif // GESTURE_DOUBLE_TAP_H
