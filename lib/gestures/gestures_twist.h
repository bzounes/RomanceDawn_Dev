//
// gestures_twist.h
// Brenden Zounes
// 12/30/2026
// Twist: steady rotation about vertical by hand, in either direction. Tells it apart
// from turning while walking, swinging an arm or tumbling the globe
//
#ifndef GESTURES_TWIST_H
#define GESTURES_TWIST_H
#include "gestures_common.h"
#include "gestures_window.h"

#define DEFAULT_POS_THRESH 5.0f // dps, slower rotation than this does not move the position

typedef struct
{
    gesture_event_t dir;  // GESTURE_TWIST_CW, GESTURE_TWIST_CCW or GESTURE_NONE. Seen from above
    uint8_t run;          // blocks in a row that looked like a twist
} gesture_twist_t;

void gesture_twist_reset(gesture_twist_t *tw);
// Call when a window block is finished
void gesture_twist_update(gesture_twist_t *tw, const gesture_window_t *win);
// Rotation of the latest sample, zero while there is no twist
gesture_rotation_t gesture_twist_rotation(const gesture_twist_t *tw, const gesture_motion_t *m, float dt);

#endif
