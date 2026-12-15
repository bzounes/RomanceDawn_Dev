//
// gesture_double_tap.c
//

#include "gesture_double_tap.h"

enum { DT_IDLE = 0, DT_FIRST, DT_SECOND };

void gesture_double_tap_init(gesture_double_tap_t *dt)
{
    dt->last_imp = -10000;
    gesture_double_tap_reset(dt);
}

void gesture_double_tap_reset(gesture_double_tap_t *dt)
{
    dt->state = DT_IDLE;
    dt->t1 = 0;
    dt->t2 = 0;
}

gesture_event_t gesture_double_tap_update(gesture_double_tap_t *dt, const gesture_frame_t *f)
{
    const int32_t horizon = f->n - GD_TAP_POST_END;   // latest sample with a known impulse status
    if (f->has_impulse)
    {
        const gesture_impulse_t *imp = &f->impulse;
        bool iso = imp->p - dt->last_imp >= GD_TAP_ISO_PRE;
        switch (dt->state)
        {
        case DT_IDLE:
            if (imp->quiet && iso)
            {
                dt->state = DT_FIRST;
                dt->t1 = imp->p;
            }
            break;
        case DT_FIRST:
        {
            int32_t d = imp->p - dt->t1;
            if (imp->valid && d >= GD_DOUBLE_DT_MIN && d <= GD_DOUBLE_DT_MAX)
            {
                dt->state = DT_SECOND;
                dt->t2 = imp->p;
            }
            else
            {
                dt->state = DT_IDLE;
            }
            break;
        }
        default:
            dt->state = DT_IDLE;            // third impulse: not a double tap
            break;
        }
        dt->last_imp = imp->p;
    }
    if (dt->state == DT_FIRST && horizon > dt->t1 + GD_DOUBLE_DT_MAX)
    {
        dt->state = DT_IDLE;
    }
    if (dt->state == DT_SECOND && horizon >= dt->t2 + GD_DOUBLE_GUARD)
    {
        dt->state = DT_IDLE;
        return GESTURE_DOUBLE_TAP;
    }
    return GESTURE_NONE;
}
