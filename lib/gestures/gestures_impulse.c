//
// gestures_impulse.c
// Brenden Zounes
// 12/17/2026
// For detecting gesture based impulses

#include "gestures_impulse.h"
#include <stddef.h>
#include "esp_log.h"

gesture_impulse_t *gesture_impulse_init(void)
{
    gesture_impulse_t *i = malloc(sizeof(gesture_impulse_t));
    if (i == NULL)
    {
        return NULL;
    }
    reset_impulse(i);
    return i;
}

gesture_imp_train_t *gesture_imp_train_init(void)
{
    gesture_imp_train_t *it = malloc(sizeof(gesture_imp_train_t));
    if(it == NULL)
    {
        return NULL;
    }
    gesture_impulse_t *i = gesture_impulse_init();
    if (i == NULL)
    {
        free(it);
        return NULL;
    }
    it->imp = i;
    reset_imp_train(it);
    return it;
}

void reset_impulse(gesture_impulse_t *imp)
{
    imp->start = -1;
    imp->a_max = -1;
}

void reset_imp_train(gesture_imp_train_t *it)
{
    it->imp_count = 0;
    it->imp_active = false;
    it->imp_train_end = -1;
}

uint8_t track_impulses(gesture_frame_t *f, gesture_imp_train_t *it)
{
    // Update impulse detection
    if (it->imp_active == false) //no impulses being tracked
    {
        if(f->amag > IMP_THRESH)
        {
            ESP_LOGI("IMPULSE","START TRACKING IMPULSE -- COUNT: %d -- MAG: %6.4f", it->imp_count, f->amag);
            // above threshold start tracking impulse
            it->imp->a_max = f->amag;
            it->imp->start = f->ts;
            it->imp_active = true;
        }
    }
    else //currently an impulse being tracked
    {
        //impulse still rising
        if (f->amag > it->imp->a_max)
        {
            ESP_LOGI("IMPULSE", "IMPULSE RISING -- PREV MAG: %6.4f, NEW MAG: %6.4f", f->amag, it->imp->a_max);
            it->imp->a_max = f->amag;
        }
        // impulse returned to normal - count if exceeds threshold
        else if (f->amag <= IMP_BASELINE)
        {
            ESP_LOGI("IMPULSE", "IMPULSE HAS SETTLED -- IMPULSE DURATION: %lld",f->ts - it->imp->start);
            it->imp_active = false;
            if (f->ts - it->imp->start < IMP_DURATION)
            {
                ESP_LOGI("IMPULSE","VALID IMPULSE DETECTED ADDING TO COUNT");
                //valid impulse detected - count towards train
                it->imp_count += 1;
                it->imp_train_end = f->ts;
            }
        }
    }
    //determine if ready to report impulse
    if (it->imp_active == false && it->imp_count > 0 && (f->ts - it->imp_train_end) > STEADY_THRESH)
    {
    
        return it->imp_count;
    }
    return 0;
}