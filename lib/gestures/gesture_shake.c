//
// gestures_shake.c
// Brenden Zounes
// 12/30/2026
// For detecting shakes
#include "gesture_shake.h"
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include "esp_timer.h"
#include "esp_log.h"

gesture_shake_t *InitShakeGesture(avg_jerk_t *data)
{
    gesture_shake_t *shake = malloc(sizeof(gesture_shake_t));
    if(shake == NULL)
    {
        return NULL;
    }
    GestureShakeReset(shake);
    return shake;
}

void GestureShakeReset(gesture_shake_t *shake)
{
    shake->shake_state = SHAKE_IDLE;
    shake->shake_t0 = 0;
    shake->shake_hold_until = 0;
    shake->shake_energy = 0.0;
}
gesture_event_t GestureShakeUpdate(gesture_shake_t *s, avg_jerk_t *data, gesture_frame_t *frame)
{
    gesture_event_t gest = GESTURE_NONE;
    if (!data->ready)
    {
        ESP_LOGI("Shakes","Data is not ready");
        return gest;
    }
    s->shake_energy += 0.25*(data->jrk_avg - s->shake_energy);
    switch (s->shake_state)
    {
    case SHAKE_IDLE:
        if (s->shake_energy >= SHAKE_ON)
        {
            ESP_LOGI("Shakes","Shake Rising: %.2f", s->shake_energy);
            s->shake_state = SHAKE_RISING;
            s->shake_t0 = frame->ts;
        }
        else
        {
            gest = GESTURE_PENDING;
        }
        break;
    case SHAKE_RISING:
        if (s->shake_energy <= SHAKE_OFF)
        {
            s->shake_state = SHAKE_IDLE;
        }
        else if (frame->ts - s->shake_t0 >= SHAKE_DUR_MIN)
        {
            //energy sustained in active shake
            ESP_LOGI("Shakes","Shake active: %.2f", s->shake_energy);
            s->shake_state = SHAKE_ACTIVE;
            s->shake_hold_until = frame->ts + SHAKE_HOLD;
        }
        ESP_LOGI("Shakes","Shake still Rising: %.2f", s->shake_energy);
        break;
    case SHAKE_ACTIVE:
        if (s->shake_energy < SHAKE_OFF)
        {
            ESP_LOGI("Shakes","Shake confirmed");
            s->shake_state = SHAKE_RECOVER;
            gest = GESTURE_SHAKE;
        }
        else
        {
            gest = GESTURE_PENDING;
        }
        break;
    case SHAKE_RECOVER:
        if (frame->ts >= s->shake_hold_until) // shake recently occured hold until settled
        {
            s->shake_state = SHAKE_IDLE;
        }
        gest = GESTURE_PENDING;
        
    }
    return gest;
}
gesture_event_t GestureShakeResolve(gesture_shake_t *s);
