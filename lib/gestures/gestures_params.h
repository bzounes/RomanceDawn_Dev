//
// gestures_params.h
// Written by client/gesture_analysis.py train. Do not edit by hand:
// change PARAMS in that script and run it again.
//
#ifndef GESTURES_PARAMS_H
#define GESTURES_PARAMS_H

// not every file that includes this uses every model
#define GP_CONST static const float __attribute__((unused))

#define GP_CAL_ACC_BIAS_X       0.0369f  // g
#define GP_CAL_ACC_BIAS_Y       (-0.0183f)  // g
#define GP_CAL_ACC_BIAS_Z       (-0.0654f)  // g
#define GP_CAL_ACC_SCALE_X      1.0009f
#define GP_CAL_ACC_SCALE_Y      1.0039f
#define GP_CAL_ACC_SCALE_Z      0.9803f
#define GP_CAL_GYR_BIAS_X       (-1.47f)  // dps
#define GP_CAL_GYR_BIAS_Y       0.57f  // dps
#define GP_CAL_GYR_BIAS_Z       (-0.565f)  // dps
#define GP_ACC_CLIP             2.0f  // g, per axis
#define GP_GYR_CLIP             250.0f  // dps, per axis
#define GP_GRAV_TAU             1.0f  // s, pull of the accelerometer on the gravity estimate
#define GP_GRAV_GATE            0.15f  // g, only while |a| is this close to 1 g
#define GP_MAX_GAP_S            0.03f  // s, a longer gap between samples gives no jerk
#define GP_TAP_TRIGGER          0.35f  // g per sample, jerk that starts a candidate
#define GP_TAP_PRE              30  // samples of history checked before the spike
#define GP_TAP_PRE_SKIP         2  // samples right before the spike left out
#define GP_TAP_PEAK             9  // samples the jerk peak may take
#define GP_TAP_GYR_PEAK         13  // samples the gyro peak may take
#define GP_TAP_TAIL             10  // sample where the ringing check starts
#define GP_TAP_POST             20  // samples after the spike before the decision
#define GP_TAP_REARM            24  // samples before a new candidate can start
#define GP_SINGLE_MIN           0.5f  // log-odds a lone tap needs
#define GP_DOUBLE_MIN_EACH      (-2.5f)  // log-odds each half of a double tap needs
#define GP_DOUBLE_MIN_SUM       0.0f  // log-odds both halves need together
#define GP_DOUBLE_GAP_MIN_US    150000  // us between the taps
#define GP_DOUBLE_GAP_MAX_US    450000  // us between the taps, also the wait before a single tap
#define GP_BLOCK                10  // samples per block
#define GP_SHAKE_BLOCKS         15  // 0.75 s
#define GP_TWIST_BLOCKS         20  // 1 s
#define GP_SHAKE_ON             2.0f  // log-odds
#define GP_SHAKE_OFF            (-3.0f)  // log-odds
#define GP_SHAKE_ON_BLOCKS      4  // blocks in a row above SHAKE_ON
#define GP_SHAKE_HOLD_US        500000  // us, taps ignored this long after a shake
#define GP_SHAKE_HARD_JERK      0.44f  // g per sample, mean jerk that separates a hard from a gentle shake
#define GP_TWIST_ON             2.5f  // log-odds
#define GP_TWIST_OFF            (-1.5f)  // log-odds
#define GP_TWIST_ON_BLOCKS      3  // blocks in a row above TWIST_ON
#define GP_TWIST_MIN_RATE       8.0f  // dps, slowest mean yaw that counts

// tap model: log-odds = bias + sum(weight * feature)
#define GP_TAP_NFEAT 5
GP_CONST GP_TAP_BIAS = -17.087941f;
GP_CONST GP_TAP_WEIGHT[GP_TAP_NFEAT] = {
    4.392846f,  // ln_jerk_peak
    3.221837f,  // ln_gyro_peak
    -2.610540f,  // ln_gyro_before
    -1.046156f,  // ln_jerk_before
    -1.234313f,  // ln_jerk_tail
};

// shake model: log-odds = bias + sum(weight * feature)
#define GP_SHAKE_NFEAT 4
GP_CONST GP_SHAKE_BIAS = 2.011573f;
GP_CONST GP_SHAKE_WEIGHT[GP_SHAKE_NFEAT] = {
    12.543560f,  // ln_lin
    -1.106640f,  // ln_gyro
    -4.164397f,  // coherence
    -3.512867f,  // ln_jerk
};

// twist model: log-odds = bias + sum(weight * feature)
#define GP_TWIST_NFEAT 9
GP_CONST GP_TWIST_BIAS = -10.251054f;
GP_CONST GP_TWIST_WEIGHT[GP_TWIST_NFEAT] = {
    -1.987036f,  // ln_yaw
    12.728642f,  // yaw_coherence
    0.427079f,  // ln_perp
    11.954675f,  // yaw_share
    -12.865173f,  // ln_lin
    6.710616f,  // ln_horiz
    3.612306f,  // ln_ripple
    6.233487f,  // ln_jerk
    1.394588f,  // ln_lin_mean
};

#endif
