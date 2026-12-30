//
// gestures_double_tap.c
// Brenden Zounes
// 12/30/2026
// Double tap: two taps close together
//
#include "gestures_double_tap.h"

void gesture_double_tap_reset(gesture_double_tap_t *d)
{
    d->ignore_until = 0;
}

gesture_event_t gesture_double_tap_update(gesture_double_tap_t *d, gesture_single_tap_t *s, const gesture_tap_t *tap)
{
    if (tap->t < d->ignore_until || tap->score < GP_DOUBLE_MIN_EACH)
    {
        return GESTURE_NONE;
    }
    const int64_t gap = tap->t - s->t;
    // the pair is judged together, so one clear tap can carry a weaker one
    if (s->waiting && gap >= GP_DOUBLE_GAP_MIN_US && gap <= GP_DOUBLE_GAP_MAX_US &&
        s->score + tap->score >= GP_DOUBLE_MIN_SUM)
    {
        gesture_single_tap_reset(s);
        d->ignore_until = tap->t + GP_DOUBLE_GAP_MAX_US;
        return GESTURE_DOUBLE_TAP;
    }
    if (!s->waiting || tap->score > s->score)
    {
        gesture_single_tap_wait(s, tap);
    }
    return GESTURE_NONE;
}
