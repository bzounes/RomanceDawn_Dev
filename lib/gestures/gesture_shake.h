//
// gestures_shake.c
// Brenden Zounes
// 12/30/2026
// For detecting shakes

#ifndef GESTURE_SHAKE_H
#define GESTURE_SHAKE_H
#include "gestures_common.h"

// tuning parameters
#define SHAKE_ON 0.80f // energy above this indicates potential shake
#define SHAKE_OFF 0.30f // energy bellow this indicates end of shake
#define SHAKE_DUR_MIN 120000 // minimum time energy must stay above the threshold
#define SHAKE_HOLD 1000000 // time for stability until detection is reliable

typedef enum
{
    SHAKE_IDLE = 0,
    SHAKE_RISING,   // energy high, waiting for IMP_SHAKE_MIN_US
    SHAKE_ACTIVE,    // shake reported, waiting for energy to drop
    SHAKE_RECOVER   // shake has been reported, wait for settle
} shake_state_t;

typedef struct 
{
    shake_state_t shake_state;
    int64_t shake_t0;
    int64_t shake_hold_until;
    float shake_energy;
} gesture_shake_t;

gesture_shake_t *InitShakeGesture(avg_jerk_t *data);
void GestureShakeReset(gesture_shake_t *shake);
gesture_event_t GestureShakeUpdate(gesture_shake_t *s, avg_jerk_t *data, gesture_frame_t *frame);
gesture_event_t GestureShakeResolve(gesture_shake_t *s);

#endif
