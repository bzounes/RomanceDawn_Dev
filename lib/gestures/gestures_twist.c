//
// gestures_twist.h
// Brenden Zounes
// 12/17/2026
// Twist gesture implementation

#include "gestures_twist.h"
#include <math.h>

// calculates horizontal twist angle 
gesture_rotation_t calc_twist(const gesture_frame_t *f)
{
    //smooth the gravity vector
    float gsx = TWIST_GRAV_ALPHA * f->g[0] + (1 - TWIST_GRAV_ALPHA) * f->g[0];
    float gsy = TWIST_GRAV_ALPHA * f->g[1] + (1 - TWIST_GRAV_ALPHA) * f->g[1];
    float gsz = TWIST_GRAV_ALPHA * f->g[2] + (1 - TWIST_GRAV_ALPHA) * f->g[2];
    // calc twist rate in deg/s
    float w = f->gyro[0] * gsx + f->gyro[1] * gsy + f->gyro[2] * gsz;
    float angle = w * f->dt;
    gesture_rotation_t rot = {angle, w};
    return rot;
}