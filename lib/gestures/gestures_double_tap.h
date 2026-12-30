//
// gestures_double_tap.h
// Brenden Zounes
// 12/30/2026
// Double tap: two taps 150 to 450 ms apart. Reported about 100 ms after the second one
//
#ifndef GESTURES_DOUBLE_TAP_H
#define GESTURES_DOUBLE_TAP_H
#include "gestures_tap.h"
#include "gestures_single_tap.h"

typedef struct
{
    int64_t ignore_until; // the end of a double tap must not start another one
} gesture_double_tap_t;

void gesture_double_tap_reset(gesture_double_tap_t *d);
// Call for every scored spike. Pairs it with the waiting tap in s, or makes it the
// new waiting tap. Returns GESTURE_DOUBLE_TAP or GESTURE_NONE
gesture_event_t gesture_double_tap_update(gesture_double_tap_t *d, gesture_single_tap_t *s, const gesture_tap_t *tap);

#endif
