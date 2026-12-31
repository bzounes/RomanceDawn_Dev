//
// gestures_taps.c
// Brenden Zounes
// 12/30/2026
// For detecting taps in a series

#ifndef GESTURE_TAPS_H
#define GESTURE_TAPS_H
#include "gestures_common.h"
//Define tuning parameters for taps
#define J_THR_1 0.468632  // Jerk threshold to trigger tracking first spike
#define J_THR_2 0.264499// Jerk threshold to trigger tracking following spikes
#define J_TOL 0  // Tolerance for jerk following bellow threshold
#define MIN_DUR_1  25010 // Minimum spike duration to be counted
#define MIN_DUR_2 29992
#define MAX_DUR_1 65000 // Maximum spike duration to be counted
#define MAX_DUR_2 65000
#define TRN_DEL  250014 //maximum delay bewteen spikes

typedef struct 
{
    //tap detection
    bool in_spike;
    int64_t t_start;
    uint8_t tap_count;
    int64_t last_tap;
    int64_t ref_until;
    uint8_t b_count;
    bool in_train;

} gesture_tap_t;

gesture_tap_t *InitTapGesture(avg_jerk_t *data);
void GestureTapReset(gesture_tap_t *taps);
gesture_event_t GestureTapUpdate(gesture_tap_t *t, avg_jerk_t *data, gesture_frame_t *frame);
gesture_event_t GestureTapResolve(gesture_tap_t *t);
#endif
