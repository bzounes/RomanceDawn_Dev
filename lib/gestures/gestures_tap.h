//
// gestures_tap.h
// Brenden Zounes
// 12/30/2026
// Finds jerk spikes and scores how much each one looks like a finger tap.
// Single tap and double tap both decide from these scores
//
#ifndef GESTURES_TAP_H
#define GESTURES_TAP_H
#include "gestures_motion.h"
#include "gestures_params.h"

typedef struct
{
    // the samples before the current one, oldest at next
    float jerk_hist[GP_TAP_PRE];
    float gyro_hist[GP_TAP_PRE];
    uint8_t next, filled;
    // the spike being measured
    bool measuring;
    uint8_t age;        // samples since the spike started
    uint8_t rearm;      // samples until a new spike may start
    float jerk_before, gyro_before;
    float jerk_peak, gyro_peak, jerk_tail;
    // the last finished spike
    int64_t t;          // when it started
    float score;        // log-odds that it was a tap
    int64_t t_start;
} gesture_tap_t;

void gesture_tap_reset(gesture_tap_t *tap);
// Returns true when a spike has just been scored, see t and score
bool gesture_tap_update(gesture_tap_t *tap, const gesture_motion_t *m, int64_t t);

#endif
