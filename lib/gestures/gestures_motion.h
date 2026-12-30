//
// gestures_motion.h
// Brenden Zounes
// 12/30/2026
// Turns a raw sensor frame into the calibrated signals the detectors use
//
#ifndef GESTURES_MOTION_H
#define GESTURES_MOTION_H
#include "gestures_common.h"

typedef struct
{
    bool started;
    float prev[3];  // calibrated acceleration of the last sample
    float up[3];    // unit vector, up as seen by the sensor
    // signals of the latest sample
    float w[3];     // dps, gyro without its offset
    float lin[3];   // g, acceleration without gravity
    float gyro;     // dps, rotation speed about any axis
    float yaw;      // dps about vertical. + is counter-clockwise seen from above
    float perp2;    // dps^2, rotation about the horizontal axes, squared
    float jerk;     // g per sample
    float lin2;     // g^2, size of lin, squared
    float horiz2;   // g^2, horizontal part of lin, squared
} gesture_motion_t;

void gesture_motion_reset(gesture_motion_t *m);
void gesture_motion_update(gesture_motion_t *m, const gesture_frame_t *f);
// log-odds of a logistic regression model
float gesture_model_score(const float *weight, const float *feat, int n, float bias);

#endif
