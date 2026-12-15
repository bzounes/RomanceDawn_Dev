//
// gesture_twist.c
//

#include "gesture_twist.h"
#include <math.h>

void gesture_twist_init(gesture_twist_t *tw)
{
    tw->angle_total = 0.0f;
    gesture_twist_reset(tw);
}

void gesture_twist_reset(gesture_twist_t *tw)
{
    tw->sign = 0;
    tw->fired = false;
    tw->angle = 0.0f;
    tw->peak = 0.0f;
    tw->e_tw = 0.0f;
    tw->e_w = 0.0f;
}

float gesture_twist_angle(const gesture_twist_t *tw)
{
    return tw->angle_total;
}

gesture_event_t gesture_twist_update(gesture_twist_t *tw, const gesture_frame_t *f)
{
    const float t = f->twist;
    tw->angle_total += t * f->dt;
    int8_t s = (t >= GD_TW_ON) ? 1 : ((t <= -GD_TW_ON) ? -1 : 0);
    if (s == 0 || s != tw->sign)
    {
        float total = tw->angle_total;
        gesture_twist_reset(tw);
        tw->angle_total = total;
        if (s == 0) return GESTURE_NONE;
        tw->sign = s;
    }
    float at = fabsf(t);
    tw->angle += at * f->dt;
    if (at > tw->peak) tw->peak = at;
    tw->e_tw += t * t;
    tw->e_w += f->wmag * f->wmag;
    if (!tw->fired && tw->angle >= GD_TW_ANGLE && tw->peak >= GD_TW_PEAK
        && tw->e_tw >= GD_TW_FRAC * tw->e_w)
    {
        tw->fired = true;
        return tw->sign > 0 ? GESTURE_TWIST_CCW : GESTURE_TWIST_CW;
    }
    return GESTURE_NONE;
}
