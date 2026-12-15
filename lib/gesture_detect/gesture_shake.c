//
// gesture_shake.c
//

#include "gesture_shake.h"

void gesture_shake_init(gesture_shake_t *sh)
{
    sh->active = false;
    sh->calm = 0;
}

bool gesture_shake_is_active(const gesture_shake_t *sh)
{
    return sh->active;
}

gesture_event_t gesture_shake_update(gesture_shake_t *sh, const gesture_frame_t *f)
{
    if (!sh->active)
    {
        if (f->shake_peaks >= GD_SHAKE_COUNT)
        {
            sh->active = true;
            sh->calm = 0;
            return GESTURE_SHAKE;
        }
        return GESTURE_NONE;
    }
    if (f->wmag < GD_SHAKE_CALM_W && f->jerk < GD_SHAKE_CALM_J)
    {
        if (++sh->calm >= GD_SHAKE_CALM_N) sh->active = false;
    }
    else
    {
        sh->calm = 0;
    }
    return GESTURE_NONE;
}
