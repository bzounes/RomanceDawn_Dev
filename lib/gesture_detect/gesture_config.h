//
// gesture_config.h
// Tunable parameters for the gesture detectors.
//
// Derived from the characterization data in client/data (see
// client/GESTURE_ANALYSIS.md).  Mirror of PARAMS in client/gesture_model.py:
// change both together, then re-run client/gesture_analysis.py.
//
// Units: g (accel), deg/s (gyro), samples at the 30 ms (33.3 Hz) IMU rate.
// Every "_N" / sample-count parameter assumes 33.3 Hz; scale them if the IMU
// task rate changes (MPU_REF in main.c).
//

#ifndef GESTURE_CONFIG_H
#define GESTURE_CONFIG_H

// ---------------------------------------------------------------- calibration
// 6-position ellipsoid fit on Stationary_* data: a_cal = (a_raw - OFF) / SCALE
#define GD_ACC_OFF_X        0.0371f
#define GD_ACC_OFF_Y       -0.0176f
#define GD_ACC_OFF_Z       -0.0676f
#define GD_ACC_SCALE_X      0.9991f
#define GD_ACC_SCALE_Y      0.9962f
#define GD_ACC_SCALE_Z      1.0197f
// Mean gyro output at rest (deg/s), refined online while at rest
#define GD_GYRO_BIAS_X     -1.336f
#define GD_GYRO_BIAS_Y      0.585f
#define GD_GYRO_BIAS_Z     -0.484f
#define GD_BIAS_ONLINE_K    0.02f   // EMA gain while resting (0 disables)

#define GD_DT_NOM           0.030f  // s

// ---------------------------------------------------------- gravity estimate
#define GD_GRAV_K           0.05f   // accel correction gain per sample
#define GD_GRAV_ACC_TOL     0.20f   // trust accel only when ||a|-1| < tol

// ------------------------------------------------------- rest (on a surface)
#define GD_REST_N           15      // 0.45 s window
#define GD_REST_GYRO_STD    0.25f   // deg/s (table <= 0.23, hand >= 0.27)
#define GD_REST_ACC_STD     0.015f  // g     (table <= 0.010)

// ----------------------------------------------- steady (held still, any pose)
#define GD_STEADY_N         8       // 0.24 s
#define GD_STEADY_W         30.0f   // deg/s
#define GD_STEADY_ACC_TOL   0.10f   // g

// ------------------------------------------------------- tap impulse detector
#define GD_TAP_J_MIN        0.30f   // g, jerk peak |a[n]-a[n-1]|
#define GD_TAP_PRE_W_MAX    50.0f   // deg/s, mean |w| over [p-10, p-2]
#define GD_TAP_POST_W_MAX   65.0f   // deg/s, mean |w| over [p+2, p+5]
#define GD_TAP_CTX_N        30      // |a| history before the peak (0.9 s)
#define GD_TAP_PRE_ASTD_MAX 0.08f   // g, std(|a|) over [p-31, p-2]
#define GD_TAP_PRE_START    10
#define GD_TAP_PRE_END      2
#define GD_TAP_POST_START   2
#define GD_TAP_POST_END     5       // impulse decision latency (samples)
#define GD_TAP_REFRACT      5       // merge ringing / hand recoil (0.15 s)
#define GD_TAP_PUSH_J       0.60f   // weak impulse ...
#define GD_TAP_PUSH_A1      0.30f   // ... followed by |a|[p+1]-1 >= A1
#define GD_TAP_PUSH_A2      0.20f   // ... and |a|[p+2]-1 >= A2 is a lift, not a tap
#define GD_TAP_ISO_PRE      20      // no other impulse 0.6 s before a first tap
#define GD_SINGLE_WAIT      20      // 0.6 s with no 2nd impulse -> single tap
#define GD_DOUBLE_DT_MIN    5       // 0.15 s
#define GD_DOUBLE_DT_MAX    20      // 0.60 s
#define GD_DOUBLE_GUARD     12      // no 3rd impulse for 0.36 s after 2nd tap

// --------------------------------------------------------------------- shake
#define GD_SHAKE_J          1.5f    // g, large jerk peak
#define GD_SHAKE_REFRACT    2
#define GD_SHAKE_WIN        33      // 1.0 s
#define GD_SHAKE_COUNT      4       // peaks inside the window
#define GD_SHAKE_CALM_W     60.0f   // deg/s
#define GD_SHAKE_CALM_J     0.5f    // g
#define GD_SHAKE_CALM_N     15      // 0.45 s of calm ends the shake lockout

// ------------------------------------------ flip over / quarter flip (pose)
#define GD_MOVE_W           60.0f   // deg/s, start of a movement
#define GD_MOVE_MAX_N       83      // 2.5 s max movement duration
#define GD_FLIP_MIN_ANGLE   140.0f  // deg
#define GD_FLIP_MIN_PEAK_W  150.0f  // deg/s
#define GD_QFLIP_MIN_ANGLE  65.0f   // deg
#define GD_QFLIP_MAX_ANGLE  125.0f  // deg
#define GD_QFLIP_MIN_PEAK_W 180.0f  // deg/s

// ------------------------------------------------------------------- liftoff
#define GD_LIFT_DV          0.15f   // g above 1 g along the resting "up" axis
#define GD_LIFT_WIN         27      // 0.8 s after rest ends to see the push
#define GD_LIFT_CONFIRM     15      // 0.45 s without returning to rest

// --------------------------------------------------------------------- twist
#define GD_TW_ON            40.0f   // deg/s about gravity to be inside a stroke
#define GD_TW_ANGLE         60.0f   // deg per stroke
#define GD_TW_PEAK          170.0f  // deg/s peak (rejects body turns while walking)
#define GD_TW_FRAC          0.60f   // share of rotation energy about gravity

#endif // GESTURE_CONFIG_H
