
//
// gestures_engine.h
// Brenden Zounes
// 12/17/2026
// Gesture driver and reporter
#include "gestures_engine.h"
#include <string.h>
#include "esp_log.h"

#define US_TO_S 1000000.0f

gesture_engine_error_t init_gesture_engine(gesture_engine_t *eng)
{
    gesture_pos_tracker_t *tpos = malloc(sizeof(gesture_pos_tracker_t));
    if (tpos == NULL)
    {
        return GESTURE_ALLOC;
    }
    // preform allocation upfront and update 
    gesture_frame_t *prev = gesture_frame_init();
    if (prev == NULL)
    {
        return GESTURE_ALLOC;
    }
    gesture_frame_t *curr = gesture_frame_init();
    if (curr == NULL)
    {
        return GESTURE_ALLOC;
    }
    gesture_impulse_t *imp = gesture_impulse_init();
    if (imp == NULL)
    {
        return GESTURE_ALLOC;
    }
    gesture_pos_init(tpos, DEFAULT_POS_THRESH);
    gesture_pos_reset(tpos);
    eng->tpos = tpos;
    eng->gest = GESTURE_NONE;
    eng->prev_frame = prev;
    eng->current_frame = curr;
    eng->imp_count = 0;
    eng->imp = imp;
    eng->imp_active = false;
    eng->imp_train_end = -1;
    return GESTURE_OK;
}

gesture_engine_error_t update_engine(gesture_engine_t *eng, mpu6050_acce_value_t *acce, mpu6050_gyro_value_t *gyro, int64_t t)
{
    if (eng->current_frame->n >= 0) //indicates if a previous frame was proccessed
    {
        // update the previous frame
        memcpy(eng->prev_frame, eng->current_frame, sizeof(gesture_frame_t));
        // update current_frame
        eng->current_frame->n += 1;
        eng->current_frame->dt = (float)(t - eng->prev_frame->ts)/US_TO_S;
    }
    else // first frame processed
    {
        eng->current_frame->n = 0;
        eng->current_frame->dt = 0;
    }
    eng->current_frame->ts = t;
    // convert from struct to a more useable format
    convert_acc_to_arr(acce, eng->current_frame->acce);
    convert_gyr_to_arr(gyro, eng->current_frame->gyro);
    memcpy(&eng->current_frame->g, &eng->current_frame->acce, 3*sizeof(float));
    // calculate magnitudes
    eng->current_frame->amag = norm3(eng->current_frame->acce);
    eng->current_frame->gmag = norm3(eng->current_frame->gyro);
    // calculate gravity unit vector
    unit3(eng->current_frame->g);

    // at this point new data has been intaken. Determine if geterure is detected
    const gesture_rotation_t rot = calc_twist(eng->current_frame);
    gesture_pos_update(eng->tpos, &rot);

    // Update impulse detection
    if (!eng->imp_active) //no impulses being tracked
    {
        
        if(eng->current_frame->amag > IMP_THRESH)
        {
            ESP_LOGI("ENGINE","START TRACKING IMPULSE -- COUNT: %d -- MAG: %6.4f", eng->imp_count, eng->current_frame->amag);
            // above threshold start tracking impulse
            eng->imp->a_max = eng->current_frame->amag;
            eng->imp->start = eng->current_frame->ts;
            eng->imp_active = true;
        }
    }
    else //currently an impulse being tracked
    {
        //impulse still rising
        if (eng->current_frame->amag > eng->imp->a_max)
        {
            ESP_LOGI("ENGINE", "IMPULSE RISING -- PREV MAG: %6.4f, NEW MAG: %6.4f", eng->current_frame->amag, eng->imp->a_max);
            eng->imp->a_max = eng->current_frame->amag;
        }
        // impulse returned to normal - count if exceeds threshold
        else if (eng->current_frame->amag <= IMP_BASELINE)
        {
            ESP_LOGI("ENGINE", "IMPULSE HAS SETTLED -- IMPULSE DURATION: %lld",eng->current_frame->ts - eng->imp->start);
            eng->imp_active = false;
            if (eng->current_frame->ts - eng->imp->start < IMP_DURATION)
            {
                ESP_LOGI("ENGINE","VALID IMPULSE DETECTED ADDING TO COUNT");
                //valid impulse detected - count towards train
                eng->imp_count += 1;
                eng->imp_train_end = eng->current_frame->ts;
            }
        }
    }
    // Report detected gesture for twist
    if (eng->tpos->active)
    {
        if (eng->tpos->direction)
        {
            eng->gest = GESTURE_TWIST_CW;
        }
        else
        {
            eng->gest = GESTURE_TWIST_CCW;
        }
    }
    else
    {
        eng->gest = GESTURE_NONE;
    }
    // Check if device has been steady for a long enough time
    if (eng->imp_active == false && eng->imp_count > 0 && (eng->current_frame->ts - eng->imp_train_end) > STEADY_THRESH)
    {
        // report based on how many impulses were counted
        switch (eng->imp_count)
        {
        case 1: // single tap
            eng->gest = GESTURE_SINGLE_TAP;
            ESP_LOGI("ENGINE","REPORTING SINGLE TAP");
            break;
        case 2: // double tap
            eng->gest = GESTURE_DOUBLE_TAP;
            ESP_LOGI("ENGINE","REPORTING DOUBLE TAP");
            break;
        default: //shake
            eng->gest = GESTURE_SHAKE;
            ESP_LOGI("ENGINE","REPORTING SHAKE");
            break;
        };
        // reset impulse tracking
        eng->imp_count = 0;
        eng->imp_active = false;
        eng->imp_train_end = -1;
    }

    return GESTURE_OK;
}   