//
// gesture_common.h
// Shared types and the signal front end used by every gesture detector.
//
// The front end runs once per IMU sample and produces a gesture_frame_t with
// calibrated signals and derived features (jerk, gravity estimate, twist
// rate, rest/steady state, tap impulses, shake peaks).  Each gesture module
// is a small state machine that consumes these frames.
//

#ifndef GESTURE_COMMON_H
#define GESTURE_COMMON_H

#include <stdbool.h>
#include <stdint.h>
#include "gesture_config.h"

#define GD_HIST         64u     // history ring (power of two, >= 37)
#define GD_SHAKE_MAXPK  32u

typedef enum
{
    GESTURE_NONE = 0,
    GESTURE_SINGLE_TAP,
    GESTURE_DOUBLE_TAP,
    GESTURE_SHAKE,
    GESTURE_FLIP_OVER,
    GESTURE_QUARTER_FLIP,
    GESTURE_LIFTOFF,
    GESTURE_TWIST_CW,
    GESTURE_TWIST_CCW,
    GESTURE_COUNT
} gesture_event_t;

typedef struct
{
    float acc_off[3];
    float acc_scale[3];
    float gyro_bias[3];
} gesture_calib_t;

// A jerk peak that was evaluated as a possible tap
typedef struct
{
    int32_t p;      // sample index of the peak
    bool valid;     // calm gyro after it and not a sustained push
    bool quiet;     // valid and calm before it (required for a first tap)
    float jpk;      // jerk at the peak (g)
} gesture_impulse_t;

// Per-sample output of the front end
typedef struct
{
    int32_t n;          // sample index
    float dt;           // s
    float a[3];         // calibrated accel (g)
    float w[3];         // bias-corrected gyro (deg/s)
    float amag, wmag, jerk;
    float g[3];         // gravity ("up") unit vector estimate, sensor frame
    float twist;        // deg/s about g (+ = counter-clockwise seen from above)
    bool rest;          // lying still on a surface
    float rest_g[3];    // mean accel direction while resting
    bool steady;        // held still in any orientation
    float steady_g[3];  // mean accel direction while steady
    bool has_impulse;
    gesture_impulse_t impulse;
    uint8_t shake_peaks;
} gesture_frame_t;

typedef struct
{
    gesture_calib_t cal;
    int32_t n;
    bool have_prev, have_g, have_ts;
    int64_t last_ts;
    float a_prev[3];
    float g[3];
    float h_j[GD_HIST], h_w[GD_HIST], h_am[GD_HIST];
    float h_a[GD_HIST][3], h_gy[GD_HIST][3];
    int32_t steady_cnt;
    int32_t last_cand;
    int32_t last_shake_pk;
    int32_t shake_t[GD_SHAKE_MAXPK];
    uint8_t shake_cnt;
} gesture_frontend_t;

// Tracks steady -> movement -> steady and reports the pose change
// (shared by the flip-over and quarter-flip detectors)
typedef struct
{
    uint8_t state;
    float ref[3];
    int32_t start;
    float peak;
} gesture_pose_tracker_t;

// -------------------------------------------------------------- vector helpers
float gd_norm3(const float v[3]);
float gd_dot3(const float a[3], const float b[3]);
void gd_unit3(float v[3]);
float gd_angle_deg(const float u[3], const float v[3]);

// ------------------------------------------------------------------ front end
void gesture_calib_default(gesture_calib_t *cal);
void gesture_frontend_init(gesture_frontend_t *fe, const gesture_calib_t *cal);
// acc in g, gyr in deg/s (as returned by mpu6050_get_acce / mpu6050_get_gyro)
void gesture_frontend_update(gesture_frontend_t *fe, int64_t ts_us,
                             const float acc[3], const float gyr[3],
                             gesture_frame_t *out);

// --------------------------------------------------------------- pose tracker
void gesture_pose_tracker_reset(gesture_pose_tracker_t *pt);
// Returns true when a movement ended in a new steady pose; angle (deg) between
// the old and new pose and the peak |w| (deg/s) during the movement.
bool gesture_pose_tracker_update(gesture_pose_tracker_t *pt, const gesture_frame_t *f,
                                 float *angle_deg, float *peak_w);

#endif // GESTURE_COMMON_H
