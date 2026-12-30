//
// gestures_single_tap.h
// Brenden Zounes
// 12/30/2026
// Single tap: one tap with no second one after it. It can only be reported once
// a double tap is ruled out, about 450 ms after the tap
//
#ifndef GESTURES_SINGLE_TAP_H
#define GESTURES_SINGLE_TAP_H
#include "gestures_tap.h"

typedef struct
{
    bool waiting;   // a tap is waiting for a possible second one
    int64_t t;
    float score;
} gesture_single_tap_t;

void gesture_single_tap_reset(gesture_single_tap_t *s);
// Hold a scored spike until a second one can no longer follow
void gesture_single_tap_wait(gesture_single_tap_t *s, const gesture_tap_t *tap);
// Call every sample. Returns GESTURE_SINGLE_TAP or GESTURE_NONE
gesture_event_t gesture_single_tap_update(gesture_single_tap_t *s, const gesture_tap_t *tap, int64_t t);

#endif
