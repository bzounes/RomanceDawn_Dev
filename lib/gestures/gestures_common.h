//
// gestures_common.h
// Brenden Zounes
// 12/17/2026
// Gesture data types and definition of the gesture frame

#ifndef GESTURES_COMMON_H
#define GESTURES_COMMON_H

#include <stdint.h>
#include "mpu6050.h"

#define DEFAULT_POS_THRESH 1.1
// impulse detection
#define IMP_THRESH 1.25
#define IMP_DURATION 100000
#define IMP_BASELINE 1.00
#define STEADY_THRESH 750000

typedef enum
{
    GESTURE_NONE = 0,
    GESTURE_TWIST_CW,
    GESTURE_TWIST_CCW,
    GESTURE_SINGLE_TAP,
    GESTURE_DOUBLE_TAP,
    GESTURE_SHAKE
} gesture_event_t;

// proccessed sensor frame used as input 
typedef struct 
{
    int32_t n; // sample index
    int64_t ts; // timestamp of sample
    float dt; // time since last sample
    float acce[3]; // accelerometer data
    float gyro[3]; // gyro data
    float amag, gmag; // accelerometer and gyro magnitude
    float g[3]; // unit vector gravity
} gesture_frame_t;

// Angle tracking state machine
typedef struct
{
    bool active; // actively moving or stationary
    bool direction; // true == CW, false = CCW
    float pos; // angle position
    float update_thresh;
} gesture_pos_tracker_t;

// Tracking impulse
typedef struct 
{
    int64_t start;
    float a_max;
} gesture_impulse_t;


// structure defining a rotation
typedef struct
{
    float angle;
    float w;
} gesture_rotation_t;

// vector normalization helper function
float norm3(const float v[3]);
// vector dot product helper function
float dot3(const float a[3], const float b[3]);
// unit vector
void unit3(float v[3]);

// initialize position tracker
void gesture_pos_init(gesture_pos_tracker_t *pos, const float thresh);
// reset the position back to 0
void gesture_pos_reset(gesture_pos_tracker_t *pos);
// update the position
void gesture_pos_update(gesture_pos_tracker_t *pos, const gesture_rotation_t *rot);
//initalize the gesture frame
gesture_frame_t *gesture_frame_init(void);
void convert_acc_to_arr(mpu6050_acce_value_t *data, float *dst);
void convert_gyr_to_arr(mpu6050_gyro_value_t *data, float *dst);
gesture_impulse_t *gesture_impulse_init(void);
void DecodeGesture(gesture_event_t gest, char *buff, size_t size);

#endif