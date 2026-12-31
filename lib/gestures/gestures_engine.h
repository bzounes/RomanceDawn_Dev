//
// gestures_engine.h
// Brenden Zounes
// 12/17/2026
// Gesture driver and reporter
#ifndef GESTURE_ENGINE_H
#define GESTURE_ENGINE_H
#include "gestures_common.h"
#include "gestures_twist.h"
#include "gesture_taps.h"
#include "gesture_shake.h"
#include "gestures_impulse.h"
#include "mpu6050.h"

typedef enum
{
    GESTURE_OK = 0,
    GESTURE_ALLOC,
    GESTURE_MISSED
} gesture_engine_error_t;

typedef struct 
{
    gesture_pos_tracker_t *tpos;
    gesture_event_t gest;
    gesture_frame_t *prev_frame;
    gesture_frame_t *current_frame;
    gesture_tap_t *tap;
    gesture_shake_t *shake;
    avg_jerk_t *data;
} gesture_engine_t;

// Initialize gesture enginer
gesture_engine_error_t init_gesture_engine(gesture_engine_t *eng);
gesture_engine_error_t update_engine(gesture_engine_t *eng, mpu6050_acce_value_t *acce, mpu6050_gyro_value_t *gyro, int64_t t);
void shutdown_engine(gesture_engine_t *eng);
void restart_gesture_engine(gesture_engine_t *eng);

#endif