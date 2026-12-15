//
// gesture_twist.h
// Twist (yaw): rotation of the device about the gravity axis, in any
// orientation.  Reports TWIST_CW / TWIST_CCW once per stroke and also keeps a
// continuous signed twist angle that can drive UI (e.g. the LED colour wheel).
//
// Algorithm
//   twist rate  tau = w . g_hat  (gyro projected on the gravity estimate from
//   the complementary filter, so it works in any orientation).
//   A stroke is a run of samples with |tau| >= 40 dps and constant sign.
//   Within a stroke accumulate angle = sum |tau| dt, peak |tau| and the share
//   of rotation energy about gravity  sum tau^2 / sum |w|^2.
//   Report once per stroke when angle >= 60 deg, peak >= 170 dps and share
//   >= 0.60 (tumbling / flipping rotates perpendicular to gravity: share ~0.04).
//   Characterization: yaw strokes median 146 deg, peak 250 dps (saturated),
//   share 0.88.  Walking contains body turns of up to 151 deg with peak
//   <= 164 dps and share 0.97: the 170 dps peak limit is what rejects them,
//   so very slow twists (< 170 dps) are deliberately not reported.
//   Direction: CCW = positive rotation about "up" (right-hand rule).
//

#ifndef GESTURE_TWIST_H
#define GESTURE_TWIST_H

#include "gesture_common.h"

typedef struct
{
    int8_t sign;
    bool fired;
    float angle, peak, e_tw, e_w;
    float angle_total;      // continuous signed twist angle (deg), not wrapped
} gesture_twist_t;

void gesture_twist_init(gesture_twist_t *tw);
void gesture_twist_reset(gesture_twist_t *tw);   // resets the stroke, keeps angle_total
gesture_event_t gesture_twist_update(gesture_twist_t *tw, const gesture_frame_t *f);
float gesture_twist_angle(const gesture_twist_t *tw);

#endif // GESTURE_TWIST_H
