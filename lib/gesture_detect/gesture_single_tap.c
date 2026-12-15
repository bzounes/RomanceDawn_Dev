//
// gesture_single_tap.c
//

#include "gesture_single_tap.h"

void gesture_single_tap_init(gesture_single_tap_t *st)
{
    st->last_imp = -10000;
    gesture_single_tap_reset(st);
}

void gesture_single_tap_reset(gesture_single_tap_t *st)
{
    st->pending = false;
    st->t1 = 0;
}

gesture_event_t gesture_single_tap_update(gesture_single_tap_t *st, const gesture_frame_t *f)
{
    if (f->has_impulse)
    {
        const gesture_impulse_t *imp = &f->impulse;
        if (st->pending)
        {
            st->pending = false;            // second impulse: not a single tap
        }
        else if (imp->quiet && imp->p - st->last_imp >= GD_TAP_ISO_PRE)
        {
            st->pending = true;
            st->t1 = imp->p;
        }
        st->last_imp = imp->p;
    }
    // report once every impulse that could fall inside the window is known
    if (st->pending && f->n - GD_TAP_POST_END >= st->t1 + GD_SINGLE_WAIT)
    {
        st->pending = false;
        return GESTURE_SINGLE_TAP;
    }
    return GESTURE_NONE;
}
