
//
// gestures_engine.c
// Brenden Zounes
// 12/17/2026
// Gesture driver and reporter
#include "gestures_engine.h"
//#include "gestures_tapulse.h"
#include <string.h>
#include "esp_log.h"
#include <math.h>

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
    avg_jerk_t *data = InitalizeRollingAvg();
    if (data == NULL)
    {
        return GESTURE_ALLOC;
    }
    gesture_tap_t *tap = InitTapGesture(data);
    if (tap == NULL)
    {
        return GESTURE_ALLOC;
    }
    gesture_shake_t *shake = InitShakeGesture(data);
    if (shake == NULL)
    {
        return GESTURE_ALLOC;
    }
    gesture_pos_init(tpos, DEFAULT_POS_THRESH);
    gesture_pos_reset(tpos);
    eng->tpos = tpos;
    eng->gest = GESTURE_NONE;
    eng->prev_frame = prev;
    eng->current_frame = curr;
    eng->tap = tap;
    eng->shake = shake;
    eng->data = data;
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
        // nothing to compare the first frame to, so its jerk is zero
        memcpy(eng->prev_frame->acce, eng->current_frame->acce, sizeof(eng->prev_frame->acce));
    }
    eng->current_frame->ts = t;
    // convert from struct to a more useable format
    convert_acc_to_arr(acce, eng->current_frame->acce);
    convert_gyr_to_arr(gyro, eng->current_frame->gyro);
    // calculate jerk from accelerometer data
    for (uint8_t j = 0; j < 3; j++)
    {
        eng->current_frame->jerk[j] = eng->current_frame->acce[j] - eng->prev_frame->acce[j];
    }
    memcpy(&eng->current_frame->g, &eng->current_frame->acce, 3*sizeof(float));
    // calculate magnitudes
    eng->current_frame->amag = norm3(eng->current_frame->acce);
    eng->current_frame->gmag = norm3(eng->current_frame->gyro);
    eng->current_frame->jmag = norm3(eng->current_frame->jerk);
    // calculate gravity unit vector
    unit3(eng->current_frame->g);
    // update rolling average
    GestureAddToAvg(eng->data, eng->current_frame->jmag);
    // update rolling rotation average for tap detection
    GestureTapSmoothRot(eng->current_frame->gmag, eng->tap);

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
    gesture_event_t ev = GESTURE_NONE;
    ev = GestureShakeUpdate(eng->shake, eng->data, eng->current_frame);
    // Check if any impulses have been reported - override twist
    if ((eng->current_frame->gmag <= 321.743) && (eng->shake->shake_state == SHAKE_IDLE || eng->shake->shake_state == SHAKE_RISING))
    {
        ev = GestureTapUpdate(eng->tap, eng->data, eng->current_frame);
    }
    else
    {
        // clear any counted taps - can't be trusted and don't want to hold
        GestureTapReset(eng->tap);
    }
    // check if shakes are being detected - override taps
    if (ev != GESTURE_NONE && ev != GESTURE_PENDING)
    {
        eng->gest = ev;
        char buff[20];
        DecodeGesture(eng->gest, buff, sizeof(buff));
        ESP_LOGI("ENGINE", "REPORTING %s", buff);
        
    }
    return GESTURE_OK;
}

void restart_gesture_engine(gesture_engine_t *eng)
{
    eng->current_frame->n = -1;
    eng->gest = GESTURE_NONE;
    gesture_pos_reset(eng->tpos);
    GestureTapReset(eng->tap);
}

void shutdown_engine(gesture_engine_t *eng)
{
    free(eng->tpos);
    free(eng->prev_frame);
    free(eng->current_frame);
    free(eng->tap);
    eng->tpos = NULL;
    eng->prev_frame = NULL;
    eng->current_frame = NULL;
    eng->tap = NULL;
}