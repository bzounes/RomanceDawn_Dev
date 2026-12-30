//
// gestures_single_tap.c
// Brenden Zounes
// 12/30/2026
// Single tap: one tap with no second one after it
//
#include "gestures_single_tap.h"

void gesture_single_tap_reset(gesture_single_tap_t *s)
{
    *s = (gesture_single_tap_t){0};
}

void gesture_single_tap_wait(gesture_single_tap_t *s, const gesture_tap_t *tap)
{
    *s = (gesture_single_tap_t){.waiting = true, .t = tap->t, .score = tap->score};
}

gesture_event_t gesture_single_tap_update(gesture_single_tap_t *s, const gesture_tap_t *tap, int64_t t)
{
    // a spike still being measured may turn out to be the second tap
    if (!s->waiting || t - s->t <= GP_DOUBLE_GAP_MAX_US || tap->measuring)
    {
        return GESTURE_NONE;
    }
    s->waiting = false;
    return (s->score >= GP_SINGLE_MIN) ? GESTURE_SINGLE_TAP : GESTURE_NONE;
}
