//
// gestures_taps.c
// Brenden Zounes
// 12/30/2026
// For detecting taps in a series

#ifndef GESTURE_TAPS_H
#define GESTURE_TAPS_H
#include "gestures_common.h"
//Define tuning parameters for taps
#define J_THR_1 0.466191  // Jerk threshold to trigger tracking first spike
#define J_THR_2 0.466191// Jerk threshold to trigger tracking following spikes
#define J_TOL 5  // Tolerance for jerk following bellow threshold
#define MIN_DUR_1  24951 // Minimum spike duration to be counted
#define MIN_DUR_2 24951
#define MAX_DUR_1 120000 // Maximum spike duration to be counted
#define MAX_DUR_2 101786
#define TRN_DEL  174939 //maximum delay bewteen spikes
#define TRN_DUR  377774 // maximum length of spike train
// for preventing false detections from set down
#define ROT_HIST_COUNT 10
#define ROT_SMOOTH_COUNT 40
#define ROT_THR 18.0f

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
    bool ignore_train;
    uint8_t smooth_idx;
    float *rot_smooth;
    uint8_t rot_idx;
    float *rot_hist;
    bool rot_ready;

} gesture_tap_t;

gesture_tap_t *InitTapGesture(avg_jerk_t *data);
void GestureTapReset(gesture_tap_t *taps);
gesture_event_t GestureTapUpdate(gesture_tap_t *t, avg_jerk_t *data, gesture_frame_t *frame);
gesture_event_t GestureTapResolve(gesture_tap_t *t);
void GestureTapSmoothRot(float gmag, gesture_tap_t *taps);

#endif
