//
// gestures_twist.c
// Brenden Zounes
// 12/30/2026
// Twist: steady rotation about vertical by hand, in either direction
//
#include "gestures_twist.h"
#include <math.h>

void gesture_twist_reset(gesture_twist_t *tw)
{
    *tw = (gesture_twist_t){.dir = GESTURE_NONE, .run = 0};
}

void gesture_twist_update(gesture_twist_t *tw, const gesture_window_t *win)
{
    gesture_means_t w;
    float ripple;
    if (!gesture_window_means(win, GP_TWIST_BLOCKS, &w, &ripple))
    {
        return;
    }
    const float yaw = fabsf(w.yaw);
    const float lin = sqrtf(w.lin2);
    // same order as TWIST_FEATURES in gesture_analysis.py
    const float feat[GP_TWIST_NFEAT] = {
        logf(yaw + 3.0f),
        yaw / (w.abs_yaw + 1.0f),                   // 1 when it only ever turns one way
        logf(sqrtf(w.perp2) + 3.0f),
        yaw / (sqrtf(yaw * yaw + w.perp2) + 3.0f),  // share of the rotation that is about vertical
        logf(lin + 0.02f),
        logf(sqrtf(w.horiz2) + 0.02f),
        logf(ripple + 1.0f),                        // fingers are less smooth than a swinging arm
        logf(w.jerk + 0.01f),
        logf(norm3(w.lin) + 0.02f),
    };
    const float score = gesture_model_score(GP_TWIST_WEIGHT, feat, GP_TWIST_NFEAT, GP_TWIST_BIAS);
    const gesture_event_t now = (w.yaw > 0.0f) ? GESTURE_TWIST_CCW : GESTURE_TWIST_CW;
    const bool turning = yaw >= GP_TWIST_MIN_RATE;
    if (tw->dir != GESTURE_NONE)
    {
        if (score < GP_TWIST_OFF || !turning || now != tw->dir)
        {
            gesture_twist_reset(tw);
        }
        return;
    }
    tw->run = (turning && score > GP_TWIST_ON) ? tw->run + 1 : 0;
    if (tw->run >= GP_TWIST_ON_BLOCKS)
    {
        tw->dir = now;
    }
}

gesture_rotation_t gesture_twist_rotation(const gesture_twist_t *tw, const gesture_motion_t *m, float dt)
{
    if (tw->dir == GESTURE_NONE)
    {
        return (gesture_rotation_t){0.0f, 0.0f};
    }
    return (gesture_rotation_t){m->yaw * dt, m->yaw};
}
