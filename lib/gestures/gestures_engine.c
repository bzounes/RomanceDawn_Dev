
//
// gestures_engine.h
// Brenden Zounes
// 12/17/2026
// Gesture driver and reporter
#include "gestures_engine.h"
#include <string.h>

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
    gesture_pos_init(tpos, DEFAULT_POS_THRESH);
    gesture_pos_reset(tpos);
    eng->tpos = tpos;
    eng->gest = GESTURE_NONE;
    eng->prev_frame = prev;
    eng->current_frame = curr;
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
    return GESTURE_OK;
}   