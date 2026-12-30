
//
// gestures_engine.h
// Brenden Zounes
// 12/17/2026
// Gesture driver and reporter
#include "gestures_engine.h"
#include <string.h>
#include "esp_log.h"
#include <math.h>

#define US_TO_S 1000000.0f

static void reset_detectors(gesture_detectors_t *d)
{
    gesture_motion_reset(&d->motion);
    gesture_window_reset(&d->window);
    gesture_tap_reset(&d->tap);
    gesture_single_tap_reset(&d->single_tap);
    gesture_double_tap_reset(&d->double_tap);
    gesture_shake_reset(&d->shake);
    gesture_twist_reset(&d->twist);
}

// Runs every detector on the new frame. Returns a tap, double tap or shake when one was
// recognized. A twist lasts, so it is kept in d->twist instead
static gesture_event_t run_detectors(gesture_detectors_t *d, const gesture_frame_t *f)
{
    gesture_event_t ev = GESTURE_NONE;
    gesture_motion_update(&d->motion, f);
    const bool scored = gesture_tap_update(&d->tap, &d->motion, f->ts);
    if (gesture_window_update(&d->window, &d->motion))
    {
        ev = gesture_shake_update(&d->shake, &d->window, f->ts);
        gesture_twist_update(&d->twist, &d->window);
    }
    if (gesture_shake_blocks(&d->shake, f->ts))
    {
        gesture_single_tap_reset(&d->single_tap);
        gesture_twist_reset(&d->twist);
        return ev;
    }
    if (scored)
    {
        ev = gesture_double_tap_update(&d->double_tap, &d->single_tap, &d->tap);
    }
    if (ev == GESTURE_NONE)
    {
        ev = gesture_single_tap_update(&d->single_tap, &d->tap, f->ts);
    }
    return ev;
}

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
    gesture_detectors_t *det = malloc(sizeof(gesture_detectors_t));
    if (det == NULL)
    {
        return GESTURE_ALLOC;
    }
    reset_detectors(det);
    gesture_pos_init(tpos, DEFAULT_POS_THRESH);
    gesture_pos_reset(tpos);
    eng->tpos = tpos;
    eng->gest = GESTURE_NONE;
    eng->prev_frame = prev;
    eng->current_frame = curr;
    eng->det = det;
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
    if (eng->current_frame->n == 0)
    {
        // nothing to compare the first frame to, so its jerk is zero
        memcpy(eng->prev_frame->acce, eng->current_frame->acce, sizeof(eng->prev_frame->acce));
    }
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

    // at this point new data has been intaken. Determine if geterure is detected
    const gesture_event_t ev = run_detectors(eng->det, eng->current_frame);
    const gesture_rotation_t rot = gesture_twist_rotation(&eng->det->twist, &eng->det->motion, eng->current_frame->dt);
    gesture_pos_update(eng->tpos, &rot);
    // taps and shakes override the twist
    eng->gest = (ev != GESTURE_NONE) ? ev : eng->det->twist.dir;

    return GESTURE_OK;
}

void restart_gesture_engine(gesture_engine_t *eng)
{
    eng->current_frame->n = -1;
    eng->gest = GESTURE_NONE;
    gesture_pos_reset(eng->tpos);
    reset_detectors(eng->det);
}

void shutdown_engine(gesture_engine_t *eng)
{
    free(eng->tpos);
    free(eng->prev_frame);
    free(eng->current_frame);
    free(eng->det);
    eng->tpos = NULL;
    eng->prev_frame = NULL;
    eng->current_frame = NULL;
    eng->det = NULL;
}