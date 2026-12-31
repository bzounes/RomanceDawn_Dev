//
// main.c
// Brenden Zounes
// 12/3/2026
//

#include "gestures_common.h"
#include <math.h>

// normalization vector function. Returns the magnitude of the vector
float norm3(const float v[3])
{
    return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

// vector dot product function. Returns the dot product result
float dot3(const float a[3], const float b[3])
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

// transforms a vector into a normalized unit vector
void unit3(float v[3])
{
    float n = norm3(v);
    if (n > 1e-6f)
    {
        v[0] /= n; v[1] /= n; v[2] /= n;
    }
    else
    {
        v[0] = 0.0f; v[1] = 0.0f; v[2] = 1.0f;
    }
}

// initialize the position tracker
void gesture_pos_init(gesture_pos_tracker_t *pos, const float thresh)
{
    pos->update_thresh = thresh;
    gesture_rotation_t rot = {0,0};
    pos->rot = rot;

}

// Reset the position tracking.
void gesture_pos_reset(gesture_pos_tracker_t *pos)
{
    pos->active = false;
    gesture_rotation_t rot = {0,0};
    pos->pos = 0.0f;
    pos->rot = rot;
}

// Update the position 
void gesture_pos_update(gesture_pos_tracker_t *pos, const gesture_rotation_t *rot)
{
    if (fabs(rot->w) >= pos->update_thresh)
    {
        if (!pos->active)
        {
            pos->active = true;
        }
        float newAngle = pos->pos + rot->angle;
        if (newAngle > 360.0f)
        {
            newAngle -= 360.f;
        }
        else if (newAngle < 0.0f)
        {
            newAngle += 360.f;
        }
        pos->pos = newAngle;
        // determine direction for reporting
        if (rot->w > 0)
        {
            pos -> direction = true;
        }
        else
        {
            pos->direction = false;
        }
    }
    else
    {
        if (pos->active)
        {
            pos->active = false;
        }
    }
    pos->rot = *rot;
}

gesture_frame_t *gesture_frame_init(void)
{
    gesture_frame_t *f = malloc(sizeof(gesture_frame_t));
    if (f == NULL)
    {
        return NULL;
    }
    f->n = -1;
    f->dt = 0.0f;
    return f;
}

// helper function for converting struct to array to make life easier
void convert_acc_to_arr(mpu6050_acce_value_t *data, float *dst)
{
    dst[0] = data->acce_x;
    dst[1] = data->acce_y;
    dst[2] = data->acce_z;
}
void convert_gyr_to_arr(mpu6050_gyro_value_t *data, float *dst)
{
    dst[0] = data->gyro_x;
    dst[1] = data->gyro_y;
    dst[2] = data->gyro_z;
}

void DecodeGesture(gesture_event_t gest, char *buff, size_t size)
{
    switch (gest)
    {
    case GESTURE_NONE:
        snprintf(buff, size, "NO GESTURE");
        break;
    case GESTURE_TWIST_CW:
        snprintf(buff, size, "CW TWIST");
        break;
    case GESTURE_TWIST_CCW:
        snprintf(buff, size, "CCW TWIST");
        break;
    case GESTURE_SINGLE_TAP:
        snprintf(buff, size, "SINGLE TAP");
        break;  
    case GESTURE_DOUBLE_TAP:
        snprintf(buff, size, "DOUBLE TAP");
        break;
    case GESTURE_SHAKE:
        snprintf(buff, size, "SHAKE");
        break;
    case GESTURE_PENDING:
        snprintf(buff, size, "PENDING");
        break;       
    default:
        snprintf(buff, size, "UNKNOWN GESTURE");
        break;          
    };
}

void AddGestRot(gesture_rotation_t *rcv, const gesture_rotation_t src)
{
    rcv->angle += src.angle;
    rcv->w += src.w;
}

avg_jerk_t *InitalizeRollingAvg(void)
{
    avg_jerk_t *data = malloc(sizeof(avg_jerk_t));
    if (data == NULL)
    {
        return NULL;
    }   
    float *vals = malloc(J_WIN*sizeof(float));
    if (vals == NULL)
    {
        return NULL;
    }
    data->jrk_vals = vals;
    data->ready = false;
    data->jrk_cnt = 0;
    data->jrk_idx = 0;
    data->jrk = 0.0;
    return data;
}

void GestureAddToAvg(avg_jerk_t *data, float jrk)
{
    data->jrk_vals[(data->jrk_idx++)] = jrk;
    data->jrk_idx = data->jrk_idx % J_WIN;
    data->jrk = jrk;
    if (data->jrk_cnt < J_WIN)
    {
        data->jrk_cnt++;
    }
    else if (!data->ready && data->jrk_cnt >= J_WIN)
    {
        data->ready = true;
    }
    if (data->ready)
    {
        data->jrk_avg = GestureCalcAvg(data->jrk_vals, data->jrk_cnt);
    }
}

float GestureCalcAvg(float *arr, uint8_t size)
{
    float sum = 0;
    for (uint8_t idx = 0; idx < size; idx++)
    {
        sum += arr[idx];
    }
    return sum / (float)size;
}
