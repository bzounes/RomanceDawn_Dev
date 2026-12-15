//
// gesture_common.c
// Signal front end shared by all gesture detectors.
//

#include "gesture_common.h"
#include <math.h>
#include <string.h>

#define GD_DEG2RAD 0.017453292519943295f
#define GD_RAD2DEG 57.29577951308232f
#define HIDX(i) ((uint32_t)(i) & (GD_HIST - 1u))

enum { POSE_SEEK = 0, POSE_REF, POSE_MOVING };

float gd_norm3(const float v[3])
{
    return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

float gd_dot3(const float a[3], const float b[3])
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

void gd_unit3(float v[3])
{
    float n = gd_norm3(v);
    if (n > 1e-6f)
    {
        v[0] /= n; v[1] /= n; v[2] /= n;
    }
    else
    {
        v[0] = 0.0f; v[1] = 0.0f; v[2] = 1.0f;
    }
}

float gd_angle_deg(const float u[3], const float v[3])
{
    float a[3] = {u[0], u[1], u[2]};
    float b[3] = {v[0], v[1], v[2]};
    gd_unit3(a);
    gd_unit3(b);
    float c = gd_dot3(a, b);
    if (c > 1.0f) c = 1.0f;
    if (c < -1.0f) c = -1.0f;
    return acosf(c) * GD_RAD2DEG;
}

void gesture_calib_default(gesture_calib_t *cal)
{
    cal->acc_off[0] = GD_ACC_OFF_X;     cal->acc_off[1] = GD_ACC_OFF_Y;     cal->acc_off[2] = GD_ACC_OFF_Z;
    cal->acc_scale[0] = GD_ACC_SCALE_X; cal->acc_scale[1] = GD_ACC_SCALE_Y; cal->acc_scale[2] = GD_ACC_SCALE_Z;
    cal->gyro_bias[0] = GD_GYRO_BIAS_X; cal->gyro_bias[1] = GD_GYRO_BIAS_Y; cal->gyro_bias[2] = GD_GYRO_BIAS_Z;
}

void gesture_frontend_init(gesture_frontend_t *fe, const gesture_calib_t *cal)
{
    memset(fe, 0, sizeof(*fe));
    if (cal) fe->cal = *cal;
    else gesture_calib_default(&fe->cal);
    fe->n = -1;
    fe->last_cand = -10000;
    fe->last_shake_pk = -10000;
    for (uint32_t i = 0; i < GD_HIST; i++) fe->h_am[i] = 1.0f;
}

static void update_gravity(gesture_frontend_t *fe, gesture_frame_t *f)
{
    if (!fe->have_g)
    {
        fe->g[0] = f->a[0]; fe->g[1] = f->a[1]; fe->g[2] = f->a[2];
        gd_unit3(fe->g);
        fe->have_g = true;
    }
    else
    {
        // propagate with gyro: body-frame gravity rotates opposite to the body
        float r[3] = {f->w[0] * GD_DEG2RAD * f->dt, f->w[1] * GD_DEG2RAD * f->dt, f->w[2] * GD_DEG2RAD * f->dt};
        float *g = fe->g;
        float cx = r[1] * g[2] - r[2] * g[1];
        float cy = r[2] * g[0] - r[0] * g[2];
        float cz = r[0] * g[1] - r[1] * g[0];
        float ng[3] = {g[0] - cx, g[1] - cy, g[2] - cz};
        gd_unit3(ng);
        // correct with accel when it looks like gravity
        if (fabsf(f->amag - 1.0f) < GD_GRAV_ACC_TOL)
        {
            const float k = GD_GRAV_K;
            for (int c = 0; c < 3; c++) ng[c] = (1.0f - k) * ng[c] + k * (f->a[c] / f->amag);
            gd_unit3(ng);
        }
        g[0] = ng[0]; g[1] = ng[1]; g[2] = ng[2];
    }
    memcpy(f->g, fe->g, sizeof(f->g));
    f->twist = gd_dot3(f->w, fe->g);
}

static void update_rest(gesture_frontend_t *fe, gesture_frame_t *f)
{
    const int32_t N = GD_REST_N;
    if (f->n < N - 1) return;
    float sg[3] = {0}, sg2[3] = {0}, sa[3] = {0}, sa2[3] = {0};
    for (int32_t i = f->n - N + 1; i <= f->n; i++)
    {
        const float *gv = fe->h_gy[HIDX(i)];
        const float *av = fe->h_a[HIDX(i)];
        for (int c = 0; c < 3; c++)
        {
            sg[c] += gv[c]; sg2[c] += gv[c] * gv[c];
            sa[c] += av[c]; sa2[c] += av[c] * av[c];
        }
    }
    float gvar = 0.0f, avar = 0.0f;
    for (int c = 0; c < 3; c++)
    {
        float mg = sg[c] / (float)N, ma = sa[c] / (float)N;
        float vg = sg2[c] / (float)N - mg * mg;
        float va = sa2[c] / (float)N - ma * ma;
        gvar += vg > 0.0f ? vg : 0.0f;
        avar += va > 0.0f ? va : 0.0f;
    }
    f->rest = sqrtf(gvar) < GD_REST_GYRO_STD && sqrtf(avar) < GD_REST_ACC_STD;
    if (f->rest)
    {
        f->rest_g[0] = sa[0] / (float)N; f->rest_g[1] = sa[1] / (float)N; f->rest_g[2] = sa[2] / (float)N;
        gd_unit3(f->rest_g);
        if (GD_BIAS_ONLINE_K > 0.0f)
        {
            for (int c = 0; c < 3; c++)
                fe->cal.gyro_bias[c] += GD_BIAS_ONLINE_K * (sg[c] / (float)N - fe->cal.gyro_bias[c]);
        }
    }
}

static void update_steady(gesture_frontend_t *fe, gesture_frame_t *f)
{
    if (f->wmag < GD_STEADY_W && fabsf(f->amag - 1.0f) < GD_STEADY_ACC_TOL) fe->steady_cnt++;
    else fe->steady_cnt = 0;
    if (fe->steady_cnt >= GD_STEADY_N)
    {
        float s[3] = {0};
        for (int32_t i = f->n - GD_STEADY_N + 1; i <= f->n; i++)
        {
            const float *av = fe->h_a[HIDX(i)];
            s[0] += av[0]; s[1] += av[1]; s[2] += av[2];
        }
        f->steady = true;
        memcpy(f->steady_g, s, sizeof(s));
        gd_unit3(f->steady_g);
    }
}

// Evaluate the jerk sample p = n - POST_END as a tap impulse (all context known)
static void update_impulse(gesture_frontend_t *fe, gesture_frame_t *f)
{
    const int32_t p = f->n - GD_TAP_POST_END;
    if (p - GD_TAP_PRE_START < 0) return;
    const float jp = fe->h_j[HIDX(p)];
    if (!(jp >= GD_TAP_J_MIN && jp >= fe->h_j[HIDX(p - 1)] && jp > fe->h_j[HIDX(p + 1)]
          && p - fe->last_cand >= GD_TAP_REFRACT))
        return;
    fe->last_cand = p;

    float pre_w = 0.0f, post_w = 0.0f;
    for (int32_t i = p - GD_TAP_PRE_START; i <= p - GD_TAP_PRE_END; i++) pre_w += fe->h_w[HIDX(i)];
    pre_w /= (float)(GD_TAP_PRE_START - GD_TAP_PRE_END + 1);
    for (int32_t i = p + GD_TAP_POST_START; i <= p + GD_TAP_POST_END; i++) post_w += fe->h_w[HIDX(i)];
    post_w /= (float)(GD_TAP_POST_END - GD_TAP_POST_START + 1);

    // |a| variability over the preceding ~0.9 s (walking / handling context)
    int32_t hi = p - GD_TAP_PRE_END;
    int32_t lo = hi - GD_TAP_CTX_N + 1;
    if (lo < 0) lo = 0;
    float s1 = 0.0f, s2 = 0.0f;
    for (int32_t i = lo; i <= hi; i++)
    {
        float v = fe->h_am[HIDX(i)];
        s1 += v; s2 += v * v;
    }
    float m = (float)(hi - lo + 1);
    float var = s2 / m - (s1 / m) * (s1 / m);
    float astd = sqrtf(var > 0.0f ? var : 0.0f);

    bool push = jp < GD_TAP_PUSH_J
                && fe->h_am[HIDX(p + 1)] - 1.0f >= GD_TAP_PUSH_A1
                && fe->h_am[HIDX(p + 2)] - 1.0f >= GD_TAP_PUSH_A2;

    f->has_impulse = true;
    f->impulse.p = p;
    f->impulse.jpk = jp;
    f->impulse.valid = post_w <= GD_TAP_POST_W_MAX && !push;
    f->impulse.quiet = f->impulse.valid && pre_w <= GD_TAP_PRE_W_MAX && astd <= GD_TAP_PRE_ASTD_MAX;
}

static void update_shake_peaks(gesture_frontend_t *fe, gesture_frame_t *f)
{
    const int32_t q = f->n - 1;
    if (q >= 1)
    {
        float jq = fe->h_j[HIDX(q)];
        if (jq >= GD_SHAKE_J && jq >= fe->h_j[HIDX(q - 1)] && jq > f->jerk
            && q - fe->last_shake_pk >= GD_SHAKE_REFRACT)
        {
            fe->last_shake_pk = q;
            if (fe->shake_cnt < GD_SHAKE_MAXPK) fe->shake_t[fe->shake_cnt++] = q;
        }
    }
    uint8_t k = 0;
    for (uint8_t i = 0; i < fe->shake_cnt; i++)
        if (f->n - fe->shake_t[i] < GD_SHAKE_WIN) fe->shake_t[k++] = fe->shake_t[i];
    fe->shake_cnt = k;
    f->shake_peaks = k;
}

void gesture_frontend_update(gesture_frontend_t *fe, int64_t ts_us,
                             const float acc[3], const float gyr[3],
                             gesture_frame_t *f)
{
    memset(f, 0, sizeof(*f));
    f->n = ++fe->n;

    // dt from the device timestamp (robust to jitter / dropped samples)
    float dt = GD_DT_NOM;
    if (fe->have_ts)
    {
        dt = (float)(ts_us - fe->last_ts) * 1e-6f;
        if (dt <= 0.0f || dt > 0.2f) dt = GD_DT_NOM;
    }
    fe->have_ts = true;
    fe->last_ts = ts_us;
    f->dt = dt;

    for (int c = 0; c < 3; c++)
    {
        f->a[c] = (acc[c] - fe->cal.acc_off[c]) / fe->cal.acc_scale[c];
        f->w[c] = gyr[c] - fe->cal.gyro_bias[c];
    }
    f->amag = gd_norm3(f->a);
    f->wmag = gd_norm3(f->w);
    if (fe->have_prev)
    {
        float d[3] = {f->a[0] - fe->a_prev[0], f->a[1] - fe->a_prev[1], f->a[2] - fe->a_prev[2]};
        f->jerk = gd_norm3(d);
    }
    fe->have_prev = true;
    memcpy(fe->a_prev, f->a, sizeof(f->a));

    uint32_t k = HIDX(f->n);
    fe->h_j[k] = f->jerk;
    fe->h_w[k] = f->wmag;
    fe->h_am[k] = f->amag;
    memcpy(fe->h_a[k], f->a, sizeof(f->a));
    memcpy(fe->h_gy[k], gyr, sizeof(f->a));

    update_gravity(fe, f);
    update_rest(fe, f);
    update_steady(fe, f);
    update_impulse(fe, f);
    update_shake_peaks(fe, f);
}

// ---------------------------------------------------------------- pose tracker
void gesture_pose_tracker_reset(gesture_pose_tracker_t *pt)
{
    pt->state = POSE_SEEK;
    pt->start = 0;
    pt->peak = 0.0f;
    pt->ref[0] = 0.0f; pt->ref[1] = 0.0f; pt->ref[2] = 1.0f;
}

bool gesture_pose_tracker_update(gesture_pose_tracker_t *pt, const gesture_frame_t *f,
                                 float *angle_deg, float *peak_w)
{
    bool done = false;
    switch (pt->state)
    {
    case POSE_SEEK:
        if (f->steady)
        {
            memcpy(pt->ref, f->steady_g, sizeof(pt->ref));
            pt->state = POSE_REF;
        }
        break;
    case POSE_REF:
        if (f->steady)
        {
            memcpy(pt->ref, f->steady_g, sizeof(pt->ref));
        }
        else if (f->wmag >= GD_MOVE_W)
        {
            pt->state = POSE_MOVING;
            pt->start = f->n;
            pt->peak = f->wmag;
        }
        break;
    default: // POSE_MOVING
        if (f->wmag > pt->peak) pt->peak = f->wmag;
        if (f->steady)
        {
            *angle_deg = gd_angle_deg(pt->ref, f->steady_g);
            *peak_w = pt->peak;
            memcpy(pt->ref, f->steady_g, sizeof(pt->ref));
            pt->state = POSE_REF;
            done = true;
        }
        else if (f->n - pt->start > GD_MOVE_MAX_N)
        {
            pt->state = POSE_SEEK;      // too long to be a gesture
        }
        break;
    }
    return done;
}
