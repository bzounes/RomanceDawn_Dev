//
// gesture_engine.h
// Runs the front end and all gesture detectors on each IMU sample and
// arbitrates between them.
//
// Usage (MpuTask, every 30 ms):
//
//     static gesture_engine_t eng;
//     gesture_engine_init(&eng, NULL);              // NULL = default calibration
//     ...
//     float acc[3] = {acce.acce_x, acce.acce_y, acce.acce_z};   // g
//     float gyr[3] = {gyro.gyro_x, gyro.gyro_y, gyro.gyro_z};   // deg/s
//     gesture_event_t ev[GESTURE_MAX_EVENTS];
//     uint8_t n = gesture_engine_update(&eng, esp_timer_get_time(), acc, gyr, ev);
//     for (uint8_t i = 0; i < n; i++) ESP_LOGI(TAG, "%s", gesture_event_name(ev[i]));
//
// Arbitration
//   * SHAKE has priority: while a shake is active every other detector is
//     reset (and liftoff waits for the next rest).
//   * A LIFTOFF, FLIP_OVER or QUARTER_FLIP cancels any pending tap (the
//     handling impulse of those movements is not a tap).
//

#ifndef GESTURE_ENGINE_H
#define GESTURE_ENGINE_H

#include "gesture_common.h"
#include "gesture_single_tap.h"
#include "gesture_double_tap.h"
#include "gesture_shake.h"
#include "gesture_flip_over.h"
#include "gesture_quarter_flip.h"
#include "gesture_liftoff.h"
#include "gesture_twist.h"

#define GESTURE_MAX_EVENTS 8
#define GESTURE_MASK(ev)   (1u << (ev))
#define GESTURE_MASK_ALL   0xFFFFFFFFu

typedef struct
{
    gesture_frontend_t fe;
    gesture_frame_t frame;          // last processed frame (for debugging / UI)
    gesture_single_tap_t single;
    gesture_double_tap_t dbl;
    gesture_shake_t shake;
    gesture_flip_over_t flip;
    gesture_quarter_flip_t qflip;
    gesture_liftoff_t lift;
    gesture_twist_t twist;
    uint32_t enabled;               // GESTURE_MASK() bits of events to report
} gesture_engine_t;

void gesture_engine_init(gesture_engine_t *eng, const gesture_calib_t *cal);
void gesture_engine_set_enabled(gesture_engine_t *eng, uint32_t mask);
// Returns the number of events written to out[] (<= GESTURE_MAX_EVENTS).
uint8_t gesture_engine_update(gesture_engine_t *eng, int64_t ts_us,
                              const float acc_g[3], const float gyr_dps[3],
                              gesture_event_t out[GESTURE_MAX_EVENTS]);
const char *gesture_event_name(gesture_event_t ev);

#endif // GESTURE_ENGINE_H
