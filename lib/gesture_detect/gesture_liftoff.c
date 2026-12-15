//
// gesture_liftoff.c
//

#include "gesture_liftoff.h"
#include <string.h>

enum { LO_WAIT_REST = 0, LO_REST, LO_LIFTING, LO_CONFIRM, LO_MOVED };

void gesture_liftoff_init(gesture_liftoff_t *lo)
{
    gesture_liftoff_reset(lo);
}

void gesture_liftoff_reset(gesture_liftoff_t *lo)
{
    lo->state = LO_WAIT_REST;
    lo->up[0] = 0.0f; lo->up[1] = 0.0f; lo->up[2] = 1.0f;
    lo->t0 = 0;
}

void gesture_liftoff_abort(gesture_liftoff_t *lo)
{
    if (lo->state != LO_WAIT_REST) lo->state = LO_MOVED;
}

gesture_event_t gesture_liftoff_update(gesture_liftoff_t *lo, const gesture_frame_t *f)
{
    if (lo->state == LO_WAIT_REST || lo->state == LO_MOVED)
    {
        if (f->rest)
        {
            lo->state = LO_REST;
            memcpy(lo->up, f->rest_g, sizeof(lo->up));
        }
    }
    else if (lo->state == LO_REST)
    {
        if (f->rest)
        {
            memcpy(lo->up, f->rest_g, sizeof(lo->up));
        }
        else
        {
            lo->state = LO_LIFTING;
            lo->t0 = f->n;
        }
    }

    if (lo->state == LO_LIFTING)
    {
        if (f->rest)
        {
            lo->state = LO_REST;
        }
        else if (gd_dot3(f->a, lo->up) >= 1.0f + GD_LIFT_DV)
        {
            lo->state = LO_CONFIRM;
            lo->t0 = f->n;
        }
        else if (f->n - lo->t0 > GD_LIFT_WIN)
        {
            lo->state = LO_MOVED;
        }
    }
    else if (lo->state == LO_CONFIRM)
    {
        if (f->rest)
        {
            lo->state = LO_REST;            // bump: back on the table
        }
        else if (f->n - lo->t0 >= GD_LIFT_CONFIRM)
        {
            lo->state = LO_MOVED;
            return GESTURE_LIFTOFF;
        }
    }
    return GESTURE_NONE;
}
