//
// gestures_shake.c
// Brenden Zounes
// 12/30/2026
// Shake: strong movement that keeps rotating back and forth
//
#include "gestures_shake.h"
#include <math.h>
#include <string.h>

void gesture_shake_reset(gesture_shake_t *s)
{
    memset(s, 0, sizeof(*s));
}

gesture_event_t gesture_shake_update(gesture_shake_t *s, const gesture_window_t *win, int64_t t)
{
    gesture_means_t w;
    if (!gesture_window_means(win, GP_SHAKE_BLOCKS, &w, NULL))
    {
        return GESTURE_NONE;
    }
    // same order as SHAKE_FEATURES in gesture_analysis.py
    const float feat[GP_SHAKE_NFEAT] = {
        logf(sqrtf(w.lin2) + 0.02f),
        logf(sqrtf(w.gyro2) + 5.0f),
        norm3(w.w) / (w.gyro + 2.0f), // near 0 when rotation cancels out, near 1 for a twist
        logf(w.jerk + 0.01f),
    };
    const float score = gesture_model_score(GP_SHAKE_WEIGHT, feat, GP_SHAKE_NFEAT, GP_SHAKE_BIAS);
    const bool hard = w.jerk > GP_SHAKE_HARD_JERK;
    if (s->active)
    {
        s->hard = s->hard || hard;
        if (score < GP_SHAKE_OFF)
        {
            s->active = false;
            s->run = 0;
            s->hold_until = t + GP_SHAKE_HOLD_US;
        }
        return GESTURE_NONE;
    }
    s->run = (score > GP_SHAKE_ON) ? s->run + 1 : 0;
    if (s->run < GP_SHAKE_ON_BLOCKS)
    {
        return GESTURE_NONE;
    }
    s->active = true;
    s->hard = hard;
    return GESTURE_SHAKE;
}

bool gesture_shake_blocks(const gesture_shake_t *s, int64_t t)
{
    return s->active || t < s->hold_until;
}
