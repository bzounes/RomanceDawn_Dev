//
// gestures_window.h
// Brenden Zounes
// 12/30/2026
// Averages over the last second, kept as a ring of short blocks. Used by twist and shake
//
#ifndef GESTURES_WINDOW_H
#define GESTURES_WINDOW_H
#include "gestures_motion.h"
#include "gestures_params.h"

#define GESTURE_WINDOW_BLOCKS GP_TWIST_BLOCKS // the longest window anyone asks for

// Means of the motion signals, over a block or over a window
typedef struct
{
    float w[3], lin[3];
    float gyro, gyro2, perp2, yaw, abs_yaw, jerk, lin2, horiz2;
} gesture_means_t;

typedef struct
{
    gesture_means_t block[GESTURE_WINDOW_BLOCKS];
    gesture_means_t sum;  // of the block being filled
    uint8_t n;            // samples in sum
    uint8_t next;         // slot for the next finished block
    uint8_t filled;       // finished blocks held
} gesture_window_t;

void gesture_window_reset(gesture_window_t *win);
// Returns true when this sample finished a block
bool gesture_window_update(gesture_window_t *win, const gesture_motion_t *m);
// Means over the last n blocks. Returns false until there are that many.
// ripple (may be NULL) is the rms change of yaw from block to block
bool gesture_window_means(const gesture_window_t *win, int n, gesture_means_t *out, float *ripple);

#endif
