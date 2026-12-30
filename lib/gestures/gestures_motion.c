//
// gestures_motion.c
// Brenden Zounes
// 12/30/2026
// Turns a raw sensor frame into the calibrated signals the detectors use
//
#include "gestures_motion.h"
#include "gestures_params.h"
#include <math.h>
#include <string.h>

#define DEG_TO_RAD 0.017453293f

static const float acc_bias[3] = {GP_CAL_ACC_BIAS_X, GP_CAL_ACC_BIAS_Y, GP_CAL_ACC_BIAS_Z};
static const float acc_scale[3] = {GP_CAL_ACC_SCALE_X, GP_CAL_ACC_SCALE_Y, GP_CAL_ACC_SCALE_Z};
static const float gyr_bias[3] = {GP_CAL_GYR_BIAS_X, GP_CAL_GYR_BIAS_Y, GP_CAL_GYR_BIAS_Z};

static float clip(float v, float limit)
{
    return fmaxf(-limit, fminf(limit, v));
}

// The gyro turns the estimate, the accelerometer slowly pulls it back. Using the
// accelerometer alone lets hand movement look like a change in orientation
static void update_up(float up[3], const float a[3], const float w[3], float dt)
{
    const float k = DEG_TO_RAD * dt;
    const float r[3] = {w[0] * k, w[1] * k, w[2] * k};
    const float u[3] = {up[0], up[1], up[2]};
    up[0] = u[0] - (r[1] * u[2] - r[2] * u[1]);
    up[1] = u[1] - (r[2] * u[0] - r[0] * u[2]);
    up[2] = u[2] - (r[0] * u[1] - r[1] * u[0]);
    const float amag = norm3(a);
    if (fabsf(amag - 1.0f) < GP_GRAV_GATE)
    {
        const float pull = fminf(dt / GP_GRAV_TAU, 1.0f);
        for (int i = 0; i < 3; i++)
        {
            up[i] += pull * (a[i] / amag - up[i]);
        }
    }
    unit3(up);
}

void gesture_motion_reset(gesture_motion_t *m)
{
    memset(m, 0, sizeof(*m));
}

void gesture_motion_update(gesture_motion_t *m, const gesture_frame_t *f)
{
    float a[3], step[3];
    for (int i = 0; i < 3; i++)
    {
        a[i] = (clip(f->acce[i], GP_ACC_CLIP) - acc_bias[i]) * acc_scale[i];
        m->w[i] = clip(f->gyro[i], GP_GYR_CLIP) - gyr_bias[i];
    }
    if (!m->started)
    {
        m->started = true;
        memcpy(m->prev, a, sizeof(a));
        memcpy(m->up, a, sizeof(a));
        unit3(m->up);
    }
    for (int i = 0; i < 3; i++)
    {
        step[i] = a[i] - m->prev[i];
        m->prev[i] = a[i];
    }
    m->jerk = (f->dt > GP_MAX_GAP_S) ? 0.0f : norm3(step); // lost samples are not a spike
    update_up(m->up, a, m->w, f->dt);
    for (int i = 0; i < 3; i++)
    {
        m->lin[i] = a[i] - m->up[i];
    }
    m->gyro = norm3(m->w);
    m->yaw = dot3(m->w, m->up);
    m->perp2 = fmaxf(m->gyro * m->gyro - m->yaw * m->yaw, 0.0f);
    m->lin2 = dot3(m->lin, m->lin);
    const float vertical = dot3(m->lin, m->up);
    m->horiz2 = fmaxf(m->lin2 - vertical * vertical, 0.0f);
}

float gesture_model_score(const float *weight, const float *feat, int n, float bias)
{
    float s = bias;
    for (int i = 0; i < n; i++)
    {
        s += weight[i] * feat[i];
    }
    return s;
}
