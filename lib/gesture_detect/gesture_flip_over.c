//
// gesture_flip_over.c
//

#include "gesture_flip_over.h"

void gesture_flip_over_init(gesture_flip_over_t *fo)
{
    fo->last_angle = 0.0f;
    gesture_flip_over_reset(fo);
}

void gesture_flip_over_reset(gesture_flip_over_t *fo)
{
    gesture_pose_tracker_reset(&fo->pose);
}

gesture_event_t gesture_flip_over_update(gesture_flip_over_t *fo, const gesture_frame_t *f)
{
    float angle, peak;
    if (gesture_pose_tracker_update(&fo->pose, f, &angle, &peak))
    {
        fo->last_angle = angle;
        if (angle >= GD_FLIP_MIN_ANGLE && peak >= GD_FLIP_MIN_PEAK_W) return GESTURE_FLIP_OVER;
    }
    return GESTURE_NONE;
}
