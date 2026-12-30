//
// gestures_window.c
// Brenden Zounes
// 12/30/2026
// Averages over the last second, kept as a ring of short blocks
//
#include "gestures_window.h"
#include <math.h>
#include <string.h>

// a += k * b
static void add_means(gesture_means_t *a, const gesture_means_t *b, float k)
{
    for (int i = 0; i < 3; i++)
    {
        a->w[i] += k * b->w[i];
        a->lin[i] += k * b->lin[i];
    }
    a->gyro += k * b->gyro;
    a->gyro2 += k * b->gyro2;
    a->perp2 += k * b->perp2;
    a->yaw += k * b->yaw;
    a->abs_yaw += k * b->abs_yaw;
    a->jerk += k * b->jerk;
    a->lin2 += k * b->lin2;
    a->horiz2 += k * b->horiz2;
}

void gesture_window_reset(gesture_window_t *win)
{
    memset(win, 0, sizeof(*win));
}

bool gesture_window_update(gesture_window_t *win, const gesture_motion_t *m)
{
    const gesture_means_t s = {
        .w = {m->w[0], m->w[1], m->w[2]}, .lin = {m->lin[0], m->lin[1], m->lin[2]},
        .gyro = m->gyro, .gyro2 = m->gyro * m->gyro, .perp2 = m->perp2,
        .yaw = m->yaw, .abs_yaw = fabsf(m->yaw), .jerk = m->jerk,
        .lin2 = m->lin2, .horiz2 = m->horiz2};
    add_means(&win->sum, &s, 1.0f / GP_BLOCK);
    if (++win->n < GP_BLOCK)
    {
        return false;
    }
    win->block[win->next] = win->sum;
    win->next = (win->next + 1) % GESTURE_WINDOW_BLOCKS;
    if (win->filled < GESTURE_WINDOW_BLOCKS)
    {
        win->filled++;
    }
    win->sum = (gesture_means_t){0};
    win->n = 0;
    return true;
}

bool gesture_window_means(const gesture_window_t *win, int n, gesture_means_t *out, float *ripple)
{
    if (n > win->filled)
    {
        return false;
    }
    *out = (gesture_means_t){0};
    float change = 0.0f, last = 0.0f;
    for (int i = 0; i < n; i++)
    {
        const gesture_means_t *b = &win->block[(win->next + GESTURE_WINDOW_BLOCKS - n + i) % GESTURE_WINDOW_BLOCKS];
        add_means(out, b, 1.0f / n);
        if (i > 0)
        {
            change += (b->yaw - last) * (b->yaw - last);
        }
        last = b->yaw;
    }
    if (ripple != NULL)
    {
        *ripple = sqrtf(change / (n - 1));
    }
    return true;
}
