//
// gesture_quarter_flip.h
// Quarter flip: the device is rolled ~90 deg (gravity direction changes by
// about a quarter turn) in one quick movement.
//
// Algorithm: same pose tracker as the flip over (steady -> move -> steady);
// QUARTER_FLIP if 65 deg <= angle <= 125 deg and peak |w| >= 180 dps.
//   Characterization: angle 85-101 deg, peak rate 197-314 dps (saturated).
//   The peak-rate limit separates it from liftoffs that also tilt the device
//   (up to 75 deg at <= 176 dps).
//   Latency: 0.24 s after the device comes to rest.
//

#ifndef GESTURE_QUARTER_FLIP_H
#define GESTURE_QUARTER_FLIP_H

#include "gesture_common.h"

typedef struct
{
    gesture_pose_tracker_t pose;
} gesture_quarter_flip_t;

void gesture_quarter_flip_init(gesture_quarter_flip_t *qf);
void gesture_quarter_flip_reset(gesture_quarter_flip_t *qf);
gesture_event_t gesture_quarter_flip_update(gesture_quarter_flip_t *qf, const gesture_frame_t *f);

#endif // GESTURE_QUARTER_FLIP_H
