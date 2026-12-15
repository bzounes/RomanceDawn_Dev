//
// gesture_flip_over.h
// Flip over: the device is turned upside down (~180 deg change of the
// gravity direction) in one quick movement.
//
// Algorithm (pose change, independent of gyro saturation)
//   1. While the device is steady (|w| < 30 dps and ||a|-1| < 0.1 g for
//      0.24 s) the mean accel direction is kept as the reference pose.
//   2. A movement starts when |w| >= 60 dps; its peak |w| is tracked.
//   3. When the device is steady again (within 2.5 s) the angle between the
//      old and new gravity direction is measured.
//   4. FLIP_OVER if angle >= 140 deg and peak |w| >= 150 dps.
//   Characterization: flip angle 152-180 deg (one sample 119 deg), peak
//   rate always saturated (>= 250 dps), movement 0.8-2.8 s.
//   Latency: 0.24 s after the device comes to rest.
//

#ifndef GESTURE_FLIP_OVER_H
#define GESTURE_FLIP_OVER_H

#include "gesture_common.h"

typedef struct
{
    gesture_pose_tracker_t pose;
    float last_angle;       // angle of the last completed movement (deg)
} gesture_flip_over_t;

void gesture_flip_over_init(gesture_flip_over_t *fo);
void gesture_flip_over_reset(gesture_flip_over_t *fo);
gesture_event_t gesture_flip_over_update(gesture_flip_over_t *fo, const gesture_frame_t *f);

#endif // GESTURE_FLIP_OVER_H
