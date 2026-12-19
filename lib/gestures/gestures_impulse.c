//
// gestures_impulse.c
// Brenden Zounes
// 12/17/2026
// For detecting gesture based impulses (single tap, double tap, shake).
// See gestures_impulse.h for how detection works.

#include "gestures_impulse.h"
#include <stddef.h>
#include <stdlib.h>
#include <string.h>
#include "esp_log.h"

#define TAG "IMPULSE"

gesture_impulse_t *gesture_impulse_init(void)
{
    gesture_impulse_t *d = malloc(sizeof(gesture_impulse_t));
    if (d == NULL)
    {
        return NULL;
    }
    gesture_impulse_reset(d);
    return d;
}

void gesture_impulse_reset(gesture_impulse_t *d)
{
    memset(d, 0, sizeof(*d));
    d->have_prev = false;
    d->shake_state = IMP_SHAKE_IDLE;
}

// weight of a new sample in an exponential average with time constant tau
static inline float ema_alpha(float dt, float tau)
{
    return (dt > 0.0f) ? dt / (tau + dt) : 0.0f;
}

bool gesture_impulse_shaking(const gesture_impulse_t *d, int64_t t)
{
    return d->shake_state != IMP_SHAKE_IDLE || t < d->shake_hold_until;
}

// true if a confirmed tap at time t would be the second (or later) tap of a train
static inline bool in_tap_train(const gesture_impulse_t *d, int64_t t)
{
    return d->tap_count > 0 && (t - d->last_tap) <= IMP_TAP_GAP_US;
}

// Run the settle check on the pending tap and add it to the train if it passes
static void resolve_pending(gesture_impulse_t *d)
{
    imp_pending_t *p = &d->pend;
    p->active = false;
    bool follow_up = in_tap_train(d, p->t);
    if (p->n > 0)
    {
        float gyro_mean = p->gyro_sum / p->n;
        float jerk_mean = p->jerk_sum / p->n;
        float ratio = follow_up ? IMP_TAP2_POST_RATIO : IMP_POST_JERK_RATIO;
        if (gyro_mean > IMP_POST_GYRO || jerk_mean > ratio * p->peak)
        {
            ESP_LOGD(TAG, "tap rejected: peak %.2f post gyro %.0f post jerk %.2f",
                     p->peak, gyro_mean, jerk_mean);
            return;
        }
    }
    d->tap_count = follow_up ? d->tap_count + 1 : 1;
    d->last_tap = p->t;
    ESP_LOGD(TAG, "tap %d confirmed: peak %.2f", d->tap_count, p->peak);
}

gesture_event_t gesture_impulse_update(gesture_impulse_t *d, const gesture_frame_t *f)
{
    const int64_t t = f->ts;
    if (!d->have_prev)
    {
        memcpy(d->prev_acce, f->acce, sizeof(d->prev_acce));
        d->have_prev = true;
        d->t_start = t;
        return GESTURE_NONE;
    }

    // jerk: change in the acceleration vector since the last sample
    float da[3] = {f->acce[0] - d->prev_acce[0],
                   f->acce[1] - d->prev_acce[1],
                   f->acce[2] - d->prev_acce[2]};
    memcpy(d->prev_acce, f->acce, sizeof(d->prev_acce));
    const float j = norm3(da);
    const float gm = f->gmag;
    d->jerk = j;

    // the gates use the background from before this sample
    const float jerk_bg = d->jerk_bg;
    const float gyro_bg = d->gyro_bg;
    d->jerk_bg += ema_alpha(f->dt, IMP_BG_TAU) * (j - d->jerk_bg);
    d->gyro_bg += ema_alpha(f->dt, IMP_GYRO_TAU) * (gm - d->gyro_bg);
    d->shake_energy += ema_alpha(f->dt, IMP_SHAKE_TAU) * (j - d->shake_energy);

    if (t - d->t_start < IMP_WARMUP_US)
    {
        return GESTURE_NONE;
    }

    // ---- shake: sustained jerk energy ----
    gesture_event_t ev = GESTURE_NONE;
    switch (d->shake_state)
    {
    case IMP_SHAKE_IDLE:
        if (d->shake_energy > IMP_SHAKE_ON)
        {
            d->shake_state = IMP_SHAKE_RISING;
            d->shake_t0 = t;
        }
        break;
    case IMP_SHAKE_RISING:
        if (d->shake_energy < 0.7f * IMP_SHAKE_ON)
        {
            d->shake_state = IMP_SHAKE_IDLE; // short burst, e.g. a hard tap
        }
        else if (t - d->shake_t0 >= IMP_SHAKE_MIN_US)
        {
            d->shake_state = IMP_SHAKE_ACTIVE;
            ev = GESTURE_SHAKE;
            ESP_LOGI(TAG, "SHAKE (energy %.2f)", d->shake_energy);
        }
        break;
    case IMP_SHAKE_ACTIVE:
        if (d->shake_energy < IMP_SHAKE_OFF)
        {
            d->shake_state = IMP_SHAKE_IDLE;
            d->shake_hold_until = t + IMP_SHAKE_HOLD_US;
        }
        break;
    }
    if (d->shake_state == IMP_SHAKE_ACTIVE || t < d->shake_hold_until)
    {
        // a shake is made of many spikes: drop any taps in progress
        d->tap_count = 0;
        d->pend.active = false;
        return ev;
    }

    // ---- taps ----
    // looser thresholds once a first tap is confirmed and a second may follow
    const bool follow_up = in_tap_train(d, t);
    const float th = follow_up ? IMP_TAP2_THRESH : IMP_TAP_THRESH;
    const float k = follow_up ? IMP_TAP2_BG_RATIO : IMP_TAP_BG_RATIO;
    const bool candidate = t >= d->refractory_until && j > th && j > k * jerk_bg &&
                           (follow_up || gyro_bg < IMP_QUIET_GYRO);

    if (d->pend.active)
    {
        if (candidate)
        {
            resolve_pending(d); // with the samples gathered so far
        }
        else
        {
            if (t - d->pend.t >= IMP_POST_SKIP_US)
            {
                d->pend.gyro_sum += gm;
                d->pend.jerk_sum += j;
                d->pend.n++;
            }
            else if (t - d->pend.t <= IMP_PEAK_WIN_US && j > d->pend.peak)
            {
                d->pend.peak = j; // a spike often spans two samples
            }
            if (t - d->pend.t >= IMP_CONFIRM_US)
            {
                resolve_pending(d);
            }
        }
    }
    if (candidate)
    {
        d->pend = (imp_pending_t){.active = true, .t = t, .peak = j};
        d->refractory_until = t + IMP_REFRACTORY_US;
        ESP_LOGD(TAG, "tap candidate: jerk %.2f bg %.2f gyro bg %.0f", j, jerk_bg, gyro_bg);
    }

    // report once no further tap can join the train
    if (!d->pend.active && d->tap_count > 0 && (t - d->last_tap) > IMP_TAP_GAP_US)
    {
        if (d->tap_count == 1)
        {
            ev = GESTURE_SINGLE_TAP;
        }
        else if (d->tap_count == 2)
        {
            ev = GESTURE_DOUBLE_TAP;
        }
        else
        {
            ESP_LOGI(TAG, "%d taps ignored", d->tap_count);
        }
        d->tap_count = 0;
    }
    return ev;
}
