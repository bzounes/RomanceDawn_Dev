//
// gestures_shake.h
// Brenden Zounes
// 12/30/2026
// Shake: strong movement that keeps rotating back and forth
//
#ifndef GESTURES_SHAKE_H
#define GESTURES_SHAKE_H
#include "gestures_window.h"

typedef struct
{
    bool active;        // being shaken now
    bool hard;          // this shake got hard. Can still turn true while active
    uint8_t run;        // blocks in a row that looked like a shake
    int64_t hold_until; // taps and twists are ignored until then
} gesture_shake_t;

void gesture_shake_reset(gesture_shake_t *s);
// Call when a window block is finished. Returns GESTURE_SHAKE once per shake
gesture_event_t gesture_shake_update(gesture_shake_t *s, const gesture_window_t *win, int64_t t);
// True during a shake and just after it
bool gesture_shake_blocks(const gesture_shake_t *s, int64_t t);

#endif
