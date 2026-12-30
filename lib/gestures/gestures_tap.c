//
// gestures_tap.c
// Brenden Zounes
// 12/30/2026
// Finds jerk spikes and scores how much each one looks like a finger tap
//
#include "gestures_tap.h"
#include <math.h>
#include <string.h>

static float tap_score(const gesture_tap_t *tap)
{
    // same order as TAP_FEATURES in gesture_analysis.py
    const float feat[GP_TAP_NFEAT] = {
        logf(tap->jerk_peak + 0.05f),
        logf(tap->gyro_peak + 5.0f),    // a table knock barely rotates the globe
        logf(tap->gyro_before + 5.0f),  // setting it down follows movement, a tap does not
        logf(tap->jerk_before + 0.01f),
        logf(tap->jerk_tail / (GP_TAP_POST - GP_TAP_TAIL + 1) + 0.01f), // ringing on a table
    };
    return gesture_model_score(GP_TAP_WEIGHT, feat, GP_TAP_NFEAT, GP_TAP_BIAS);
}

static void start_spike(gesture_tap_t *tap, int64_t t)
{
    const int n = GP_TAP_PRE - GP_TAP_PRE_SKIP;
    tap->jerk_before = tap->gyro_before = 0.0f;
    for (int i = 0; i < n; i++)
    {
        const int k = (tap->next + i) % GP_TAP_PRE;
        tap->jerk_before += tap->jerk_hist[k] / n;
        tap->gyro_before += tap->gyro_hist[k] / n;
    }
    tap->jerk_peak = tap->gyro_peak = tap->jerk_tail = 0.0f;
    tap->measuring = true;
    tap->age = 0;
    tap->rearm = GP_TAP_REARM;
    tap->t_start = t;
}

void gesture_tap_reset(gesture_tap_t *tap)
{
    memset(tap, 0, sizeof(*tap));
}

bool gesture_tap_update(gesture_tap_t *tap, const gesture_motion_t *m, int64_t t)
{
    if (tap->rearm > 0)
    {
        tap->rearm--;
    }
    if (tap->rearm == 0 && tap->filled == GP_TAP_PRE && m->jerk > GP_TAP_TRIGGER)
    {
        start_spike(tap, t);
    }
    tap->jerk_hist[tap->next] = m->jerk;
    tap->gyro_hist[tap->next] = m->gyro;
    tap->next = (tap->next + 1) % GP_TAP_PRE;
    if (tap->filled < GP_TAP_PRE)
    {
        tap->filled++;
    }
    if (!tap->measuring)
    {
        return false;
    }
    if (tap->age < GP_TAP_PEAK)
    {
        tap->jerk_peak = fmaxf(tap->jerk_peak, m->jerk);
    }
    if (tap->age < GP_TAP_GYR_PEAK)
    {
        tap->gyro_peak = fmaxf(tap->gyro_peak, m->gyro);
    }
    if (tap->age >= GP_TAP_TAIL)
    {
        tap->jerk_tail += m->jerk;
    }
    if (tap->age++ < GP_TAP_POST)
    {
        return false;
    }
    tap->measuring = false;
    tap->t = tap->t_start;
    tap->score = tap_score(tap);
    return true;
}
