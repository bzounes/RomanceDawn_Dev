//
// gestures_impulse.c
// Brenden Zounes
// 12/17/2026
// For detecting gesture based impulses

#include "gestures_impulse.h"
#include <stddef.h>
#include "esp_log.h"

#define TAG "IMPULSE"

static inline float ema_alpha(float dt, float tau)
{
    return (dt > 0.0f) ? dt / (tau + dt) : 0.0f;
}

static inline bool in_tap_train(const gesture_impulse_t *i, int64_t t)
{
    return i->tap_count > 0 && (t - i->last_tap) <= IMP_TAP_GAP_US;
}

static void resolve_pending(gesture_impulse_t *i)
{
    imp_pending_t *p = &i->pend;
    p->active = false;
    bool follow_up = in_tap_train(i, p->t);
    if (p->n > 0)
    {
        float gyro_mean = p->gyro_sum / p->n;
        float jerk_mean = p->jerk_sum / p->n;
        float ratio = follow_up ? IMP_TAP2_POST_RATIO : IMP_POST_JERK_RATIO;
        if (gyro_mean > IMP_POST_GYRO || jerk_mean > ratio * p->peak)
        {       
            ESP_LOGD(TAG, "tap rejected: peak %.2f post gyro %.0f post jerk %.2f",
                     p->peak, gyro_mean, jerk_mean);
            return; // failed the settle check, do not count it
        }
    }
    i->tap_count = follow_up ? i->tap_count + 1 : 1;
    i->last_tap = p->t;
    ESP_LOGD(TAG, "tap %d confirmed: peak %.2f", i->tap_count, p->peak);
}

gesture_impulse_t *gesture_impulse_init(void)
{
    gesture_impulse_t *i = malloc(sizeof(gesture_impulse_t));
    if (i == NULL)
    {
        return NULL;
    }
    gesture_impulse_reset(i);
    return i;
}

void gesture_impulse_reset(gesture_impulse_t *i)
{
    memset(i, 0, sizeof(*i));
    i->have_prev = false;
    i->shake_state = IMP_SHAKE_IDLE;
}

gesture_event_t gesture_impulse_update(gesture_impulse_t *i, const gesture_frame_t *f)
{
    const int64_t t = f->ts;
    if (!i->have_prev)
    {
        memcpy(i->prev_acce, f->acce, sizeof(i->prev_acce));
        i->have_prev = true;
        i->t_start = t;
        return GESTURE_NONE;        
    }
    const float gm = f->gmag;
    const float j = f->jmag;
    i->jerk = j;
    const float jerk_bg = i->jerk_bg;
    const float gyro_bg = i->gyro_bg;
    i->jerk_bg += ema_alpha(f->dt, IMP_BG_TAU) * (j - i->jerk_bg);
    i->gyro_bg += ema_alpha(f->dt, IMP_GYRO_TAU) * (gm - i->gyro_bg);
    i->shake_energy += ema_alpha(f->dt, IMP_SHAKE_TAU) * (j - i->shake_energy);

    if (t - i->t_start < IMP_WARMUP_US)
    {
        return GESTURE_NONE;
    }

    // shake == sustained energy
    gesture_event_t ev = GESTURE_NONE;
    switch (i->shake_state)
    {
    case IMP_SHAKE_IDLE: // currently not traking a potential shake
        if (i->shake_energy > IMP_SHAKE_ON)
        {
            ESP_LOGD(TAG, "Potential shake detected. Start tracking");
            i->shake_state = IMP_SHAKE_RISING;
            i->shake_t0 = t;
        }
        break;
    case IMP_SHAKE_RISING: // potential shake occuring
        if (i->shake_energy < 0.7f * IMP_SHAKE_ON) // drop bellow full energy
        {
            i->shake_state = IMP_SHAKE_IDLE; // short burst, e.g. a hard tap
        }
        else if (t - i->shake_t0 >= IMP_SHAKE_MIN_US)
        {
            // energy sustained for minimum time
            i->shake_state = IMP_SHAKE_ACTIVE;
            ev = GESTURE_SHAKE;
            ESP_LOGI(TAG, "SHAKE (energy %.2f)", i->shake_energy);
        }
        break;
    case IMP_SHAKE_ACTIVE:
        if (i->shake_energy < IMP_SHAKE_OFF) //energy has fallen off
        {
            ESP_LOGD(TAG, "Shake rejected energy fell off (energy %.2f)", i->shake_energy);
            i->shake_state = IMP_SHAKE_IDLE;
            i->shake_hold_until = t + IMP_SHAKE_HOLD_US; //wait for residual
        }
        break;
    }
    // Shake has been detected. Reset impulse peak count
    if (i->shake_state == IMP_SHAKE_ACTIVE || t < i->shake_hold_until)
    {
        i->tap_count = 0;
        i->pend.active = false;
        return ev;
    }  
    // Single tap = fast impulse with no follow up
    const bool follow_up = in_tap_train(i, t); // check if in pulse train
    const float th = follow_up ? IMP_TAP2_THRESH : IMP_TAP_THRESH; //change thresh for first or second tap
    const float k = follow_up ? IMP_TAP2_BG_RATIO : IMP_TAP_BG_RATIO; // change BG ratio for first vs second tap
    const bool candidate = t >= i->refractory_until && j > th && j > k * jerk_bg &&
                           (follow_up || gyro_bg < IMP_QUIET_GYRO); //filter out unintentional impulses

    if (i->pend.active) //already in a tap train
    {
        if (candidate)
        {
            resolve_pending(i); // with the samples gathered so far
        }
        else
        {
            if (t - i->pend.t >= IMP_POST_SKIP_US) // ringing after first tap
            {
                i->pend.gyro_sum += gm;
                i->pend.jerk_sum += j;
                i->pend.n++;
            }
            else if (t - i->pend.t <= IMP_PEAK_WIN_US && j > i->pend.peak)
            {
                i->pend.peak = j; // update peak as rising within window
            }
            if (t - i->pend.t >= IMP_CONFIRM_US) // window exceeded determine if tap
            {
                resolve_pending(i);
            }
        }
    }
    // if canidate is avaialble verify
    if (candidate)
    {
        i->pend = (imp_pending_t){.active = true, .t = t, .peak = j};
        i->refractory_until = t + IMP_REFRACTORY_US;
        ESP_LOGD(TAG, "tap candidate: jerk %.2f bg %.2f gyro bg %.0f", j, jerk_bg, gyro_bg);
    }
    // no further taps are available to join the train
    if (!i->pend.active && i->tap_count > 0 && (t - i->last_tap) > IMP_TAP_GAP_US)
    {
        if (i->tap_count == 1)
        {
            ev = GESTURE_SINGLE_TAP;
        }
        else if (i->tap_count == 2)
        {
            ev = GESTURE_DOUBLE_TAP;
        }
        else
        {
            ESP_LOGI(TAG, "%d taps ignored", i->tap_count);
        }
        i->tap_count = 0;
    }
    return ev;   
}

