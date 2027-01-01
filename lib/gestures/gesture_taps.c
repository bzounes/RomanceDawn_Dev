//
// gestures_taps.c
// Brenden Zounes
// 12/30/2026
// For detecting taps in a series
#include "gesture_taps.h"
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include "esp_timer.h"
#include "esp_log.h"

gesture_tap_t *InitTapGesture(avg_jerk_t *data)
{
    gesture_tap_t *taps = malloc(sizeof(gesture_tap_t));
    if (taps == NULL)
    {
        return NULL;
    }
    float *rot_smooth = malloc(sizeof(float)*ROT_SMOOTH_COUNT);
    if(rot_smooth == NULL)
    {
        return NULL;
    }
    float *rot_hist = malloc(sizeof(float)*ROT_HIST_COUNT);
    if(rot_hist == NULL)
    {
        return NULL;
    }
    taps->rot_smooth = rot_smooth;
    taps->rot_hist = rot_hist;
    GestureTapReset(taps);
    return taps;
}
void GestureTapReset(gesture_tap_t *taps)
{
    taps->in_spike = false;
    taps->t_start = 0;
    taps->tap_count = 0;
    taps->last_tap = 0;
    taps->ref_until = 0;
    taps->b_count = 0;
    taps->in_train = false;
    taps->ignore_train = true;
    taps->smooth_idx = 0;
    taps->rot_idx = ROT_HIST_COUNT;
    taps->rot_ready = false;
}

gesture_event_t GestureTapUpdate(gesture_tap_t *t, avg_jerk_t *data, gesture_frame_t *frame)
{
    gesture_event_t gest = GESTURE_NONE;
    if(!data->ready || !t->rot_ready) //fill up average windows
    {
        //ESP_LOGI("Taps","Data is not ready");
        return gest;
    }
    if (data->jrk_avg >= (t->tap_count > 0 ? J_THR_2 : J_THR_1) && !t->in_spike) // jrk rises but no spike detected
    {
        //ESP_LOGI("TAPS","Spike is rising - %.2f", data->jrk_avg);
        if (t->tap_count > 0)
        {
            // check if min delay has been exceeded
            int64_t now = frame->ts;
            if (now - t->last_tap < TRN_DEL)
            {
                // not enough time has passed since last spike so ignore
                return gest;
            }
        }
        if (t->tap_count == 0) // ignore train if in movement during first impulse
        {
            uint8_t oldest = (t->rot_idx + 1) % ROT_HIST_COUNT;
            t->ignore_train = t->rot_hist[oldest] > ROT_THR;
        }
        t->in_spike = true;
        t->t_start = esp_timer_get_time();
        t->b_count = 0;
        return gest; // spike pending
    }
    else if (data->jrk_avg >= (t->tap_count > 0 ? J_THR_2 : J_THR_1) && t->in_spike)
    {
        //ESP_LOGI("TAPS","Spike is rising - %.2f", data->jrk_avg);
        // reset tolerance count
        t->b_count = 0;
        return gest; //spike pending
    }
    else if (data->jrk_avg < (t->tap_count > 0 ? J_THR_2 : J_THR_1) && t->in_spike)
    {
        //ESP_LOGI("TAPS","Spike has fallen- %.2f", data->jrk_avg);
        t->b_count++;
        if (t->b_count > J_TOL) // reasonably exited spike
        {
            // check that duration is within bounds
            int64_t now = frame->ts;
            if ((now - t->t_start >= (t->tap_count > 0 ? MIN_DUR_2 : MIN_DUR_1)) && (now - t->t_start < (t->tap_count > 0 ? MAX_DUR_2 : MAX_DUR_1)) )
            {
                
                //spike within range so count as spike
                t->tap_count++;
                t->last_tap = now;
                if (!t->in_train)
                {
                    t->in_train = true;
                }
                ESP_LOGI("TAPS","Counting spike. Count: %d", t->tap_count);
            }
            t->in_spike = false;
        }
    }
    // if in train do not resolve yet
    if (!t->in_spike && t->in_train)
    {
        int64_t now = esp_timer_get_time();
        if (now - t->last_tap > TRN_DUR) // want wait until we are sure the train is done 
        {
            //ESP_LOGI("TAPS","Resolving Spikes");
            // enough time has passed to resolve
            gest = t->ignore_train ? GESTURE_NONE : GestureTapResolve(t);
            t->in_train = false;
            t->tap_count = 0;
        }
    }
    return gest;
}

gesture_event_t GestureTapResolve(gesture_tap_t *t)
{
    if (t->tap_count == 1)
    {
        return GESTURE_SINGLE_TAP;
    }
    else if (t->tap_count ==2)
    {
        return GESTURE_DOUBLE_TAP;
    }
    return GESTURE_NONE; // not a tap or double tap
}

void GestureTapSmoothRot(float gmag, gesture_tap_t *taps)
{
    taps->rot_smooth[taps->smooth_idx++] = gmag;
    if (taps->smooth_idx == ROT_SMOOTH_COUNT)
    {
        taps->smooth_idx = 0;
        if (!taps->rot_ready)
        {
            taps->rot_ready = true;
        }
    }
    if(taps->rot_ready)
    {
        // calculate new rolling average
        float sum = 0;
        for (uint8_t idx = 0; idx < ROT_SMOOTH_COUNT; idx++)
        {
            sum += taps->rot_smooth[idx];
        }
        float avg = sum / (float)ROT_SMOOTH_COUNT;
        if (taps->rot_idx >= ROT_HIST_COUNT) // first average since a reset
        {
            for (uint8_t idx = 0; idx < ROT_HIST_COUNT; idx++)
                taps->rot_hist[idx] = avg;
            taps->rot_idx = 0;
        }
        else
        {
            taps->rot_idx = (taps->rot_idx + 1) % ROT_HIST_COUNT;
            taps->rot_hist[taps->rot_idx] = avg;
        }
    }
}
