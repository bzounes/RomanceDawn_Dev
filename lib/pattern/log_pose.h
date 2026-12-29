//
// log_pose.h
// Log Pose pattern: a compass needle that stays fixed in the room while the
// globe turns around it. When the log sets, dawn breaks over the globe and the
// needle swings to the next island.
//
#ifndef LOG_POSE_H
#define LOG_POSE_H

#include <stdint.h>
#include <stdbool.h>
#include "led_control.h"
#include "grav_map.h"

#define LOG_POSE_VOYAGE_DEFAULT 60.0f // seconds until the log sets
#define LOG_POSE_VOYAGE_MIN 60.0f
#define LOG_POSE_VOYAGE_MAX 1800.0f

typedef struct
{
    // configuration
    RGB abyss; // sea at the bottom of the globe
    RGB crest; // sea at the horizon
    RGB sky; // above the horizon
    RGB lamp; // needle color before the island tint
    float voyage; // seconds until the log sets
    vec3 led[MAX_LED]; // unit direction of each LED

    // orientation. All vectors are unit vectors in the globe (sensor) frame
    bool ready; // false until the first IMU frame seeds the orientation
    int64_t last_ts; // timestamp of the last IMU frame used (us)
    vec3 up;
    vec3 heading; // horizontal direction to the island, fixed in the room
    vec3 needle; // where the needle is drawn, springs toward the heading
    vec3 vel; // needle velocity (rad/s)
    float turn; // radians left to swing to the next heading

    // gyro bias tracking (deg/s)
    vec3 bias;
    vec3 gyro_avg;
    float still; // seconds without movement

    // voyage
    float clock; // time for the swell and tremble (s), wraps around zero
    float elapsed; // time spent sailing to the current island (s)
    float dawn; // time since dawn broke (s), negative while sailing
    uint8_t island;
} log_pose_param_t;

void LogPoseInit(log_pose_param_t *p);
// Advance by one IMU frame. acce in g, gyro in deg/s, jerk in g per frame, ts in us.
// Repeated calls with the same timestamp are ignored
void LogPoseUpdate(log_pose_param_t *p, const float acce[3], const float gyro[3], const float jerk[3], int64_t ts);
// Change the voyage length, clamped to the limits above
void LogPoseAdjustVoyage(log_pose_param_t *p, float seconds);
// Render all MAX_LED colors at full brightness
void LogPoseRender(const log_pose_param_t *p, RGB *out);

#endif
