//
// gestures_impulse.h
// Brenden Zounes
// 12/17/2026
// For detecting gesture based impulses (single tap, double tap, shake)
//
// Detection is based on "jerk": the per-sample change in the acceleration
// vector, |a[n] - a[n-1]| in g. Gravity is constant from one sample to the
// next, so this ignores orientation, and a tap shows up as a sharp spike that
// is far above the background. The raw magnitude |a| is not used, because a
// tap at right angles to gravity or against gravity barely changes it.
//
// A tap is accepted in two stages:
//   1. Candidate: the jerk spike is above IMP_TAP_THRESH, IMP_TAP_BG_RATIO
//      times the recent background jerk, and the device was not rotating
//      before the spike (gyro background below IMP_QUIET_GYRO).
//   2. Confirm: over the next IMP_CONFIRM_US the device settles again. The
//      mean gyro stays below IMP_POST_GYRO and the mean jerk stays below
//      IMP_POST_JERK_RATIO times the spike. Twists, set-downs, lift-offs and
//      footsteps fail this check because the motion continues after the spike.
//
// Confirmed taps are grouped into a train. A second tap within IMP_TAP_GAP_US
// of the first makes a double tap. It uses looser IMP_TAP2_* thresholds,
// because the second tap is often much weaker and lands while the first is
// still ringing. The train is reported once IMP_TAP_GAP_US passes with no new
// tap. Three or more taps are ignored.
//
// Shake is detected separately from a slow average of the jerk (sustained
// energy), not from a tap count. While a shake is in progress, and for
// IMP_SHAKE_HOLD_US after it, taps are ignored.
//
// All times are in microseconds and all rates are per second, so the
// thresholds do not depend on the sample rate. Tuned on client/data at 33 Hz;
// retune with client/gesture_sim.py on 50 Hz data, which uses the same names.
#ifndef GESTURES_IMPULSE_H
#define GESTURES_IMPULSE_H
#include <stdint.h>
#include <stdbool.h>
#include "gestures_common.h"

// --- tap candidate (first tap) ---
#define IMP_TAP_THRESH        0.25f   // g, minimum jerk spike
#define IMP_TAP_BG_RATIO      4.0f    // spike must be this many times the background jerk
#define IMP_QUIET_GYRO        40.0f   // dps, gyro background must be below this before the tap
#define IMP_BG_TAU            0.10f   // s, time constant of the background jerk average
#define IMP_GYRO_TAU          0.15f   // s, time constant of the gyro background average
#define IMP_REFRACTORY_US     120000  // us, ignore new spikes this long after a candidate (ringing)
#define IMP_PEAK_WIN_US       50000   // us, a spike's peak may land this long after it starts

// --- tap confirmation (the device settles after the tap) ---
#define IMP_CONFIRM_US        160000  // us, length of the settle check after the spike
#define IMP_POST_SKIP_US      90000   // us, skip the spike's own ringing at the start of the check
#define IMP_POST_GYRO         70.0f   // dps, mean gyro over the check must be below this
#define IMP_POST_JERK_RATIO   0.40f   // mean jerk over the check must be below this x spike

// --- second tap of a double tap (looser) ---
#define IMP_TAP_GAP_US        500000  // us, max time between taps; also the wait before reporting
#define IMP_TAP2_THRESH       0.15f   // g
#define IMP_TAP2_BG_RATIO     1.2f
#define IMP_TAP2_POST_RATIO   0.70f   // no gyro gate for the second tap

// --- shake ---
#define IMP_SHAKE_TAU         0.25f   // s, time constant of the shake energy average
#define IMP_SHAKE_ON          0.90f   // g, energy above this starts a possible shake
#define IMP_SHAKE_OFF         0.30f   // g, energy below this ends the shake
#define IMP_SHAKE_MIN_US      250000  // us, energy must stay high this long to count
#define IMP_SHAKE_HOLD_US     500000  // us, taps ignored this long after a shake ends

#define IMP_WARMUP_US         300000  // us, no detections while the averages settle at start

typedef enum
{
    IMP_SHAKE_IDLE = 0,
    IMP_SHAKE_RISING,   // energy high, waiting for IMP_SHAKE_MIN_US
    IMP_SHAKE_ACTIVE    // shake reported, waiting for energy to drop
} imp_shake_state_t;

// Tap waiting for its settle check
typedef struct
{
    bool active;
    int64_t t;          // time of the spike
    float peak;         // largest jerk of the spike
    float gyro_sum;     // sums over the settle check
    float jerk_sum;
    uint8_t n;
} imp_pending_t;

typedef struct
{
    bool have_prev;
    float prev_acce[3];
    int64_t t_start;

    // running averages
    float jerk_bg;      // background jerk (g)
    float gyro_bg;      // background gyro magnitude (dps)
    float shake_energy; // slow jerk average (g)
    float jerk;         // jerk of the latest sample, for debugging

    // taps
    imp_pending_t pend;
    uint8_t tap_count;
    int64_t last_tap;
    int64_t refractory_until;

    // shake
    imp_shake_state_t shake_state;
    int64_t shake_t0;
    int64_t shake_hold_until;
} gesture_impulse_t;

gesture_impulse_t *gesture_impulse_init(void);
void gesture_impulse_reset(gesture_impulse_t *d);
// Feed one frame. Returns GESTURE_SINGLE_TAP, GESTURE_DOUBLE_TAP, GESTURE_SHAKE
// or GESTURE_NONE. A single tap is reported IMP_TAP_GAP_US after the tap,
// once a second tap can no longer follow.
gesture_event_t gesture_impulse_update(gesture_impulse_t *d, const gesture_frame_t *f);
// True while a shake is building or in progress, or just after one
bool gesture_impulse_shaking(const gesture_impulse_t *d, int64_t t);
#endif
