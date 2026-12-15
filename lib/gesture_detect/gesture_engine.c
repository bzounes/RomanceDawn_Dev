//
// gesture_engine.c
//

#include "gesture_engine.h"

static const char *const s_names[GESTURE_COUNT] = {
    "NONE", "SINGLE_TAP", "DOUBLE_TAP", "SHAKE", "FLIP_OVER",
    "QUARTER_FLIP", "LIFTOFF", "TWIST_CW", "TWIST_CCW",
};

const char *gesture_event_name(gesture_event_t ev)
{
    return ((unsigned)ev < GESTURE_COUNT) ? s_names[ev] : "?";
}

void gesture_engine_init(gesture_engine_t *eng, const gesture_calib_t *cal)
{
    gesture_frontend_init(&eng->fe, cal);
    gesture_single_tap_init(&eng->single);
    gesture_double_tap_init(&eng->dbl);
    gesture_shake_init(&eng->shake);
    gesture_flip_over_init(&eng->flip);
    gesture_quarter_flip_init(&eng->qflip);
    gesture_liftoff_init(&eng->lift);
    gesture_twist_init(&eng->twist);
    eng->enabled = GESTURE_MASK_ALL;
}

void gesture_engine_set_enabled(gesture_engine_t *eng, uint32_t mask)
{
    eng->enabled = mask;
}

static void push(gesture_engine_t *eng, gesture_event_t ev, gesture_event_t *out, uint8_t *n)
{
    if (ev != GESTURE_NONE && (eng->enabled & GESTURE_MASK(ev)) && *n < GESTURE_MAX_EVENTS) out[(*n)++] = ev;
}

uint8_t gesture_engine_update(gesture_engine_t *eng, int64_t ts_us,
                              const float acc_g[3], const float gyr_dps[3],
                              gesture_event_t out[GESTURE_MAX_EVENTS])
{
    uint8_t n = 0;
    const gesture_frame_t *f = &eng->frame;
    gesture_frontend_update(&eng->fe, ts_us, acc_g, gyr_dps, &eng->frame);

    bool was_active = gesture_shake_is_active(&eng->shake);
    push(eng, gesture_shake_update(&eng->shake, f), out, &n);
    if (gesture_shake_is_active(&eng->shake) || was_active)
    {
        gesture_single_tap_reset(&eng->single);
        gesture_double_tap_reset(&eng->dbl);
        gesture_flip_over_reset(&eng->flip);
        gesture_quarter_flip_reset(&eng->qflip);
        gesture_twist_reset(&eng->twist);
        gesture_liftoff_abort(&eng->lift);
        return n;
    }

    gesture_event_t e[6];
    e[0] = gesture_single_tap_update(&eng->single, f);
    e[1] = gesture_double_tap_update(&eng->dbl, f);
    e[2] = gesture_flip_over_update(&eng->flip, f);
    e[3] = gesture_quarter_flip_update(&eng->qflip, f);
    e[4] = gesture_liftoff_update(&eng->lift, f);
    e[5] = gesture_twist_update(&eng->twist, f);
    for (int i = 0; i < 6; i++) push(eng, e[i], out, &n);

    if (e[2] != GESTURE_NONE || e[3] != GESTURE_NONE || e[4] != GESTURE_NONE)
    {
        gesture_single_tap_reset(&eng->single);
        gesture_double_tap_reset(&eng->dbl);
    }
    return n;
}
