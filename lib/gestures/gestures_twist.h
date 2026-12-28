//
// gestures_twist.h
// Brenden Zounes
// 12/17/2026
// Twist gesture api
#ifndef GESTURES_TWIST_H
#define GESTURES_TWIST_H
#include "gestures_common.h"

//  Gesture tuning
#define TWIST_GRAV_ALPHA 0.9
#define TWIST_MIN_RUN 1
#define DEFAULT_POS_THRESH 5.0f // deg/s. Slower readings are treated as gyro bias, measured up to 1.3 at rest

gesture_rotation_t calc_twist(const gesture_frame_t *f);

#endif