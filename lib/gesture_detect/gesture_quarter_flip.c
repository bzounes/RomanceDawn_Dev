//
// gesture_quarter_flip.c
//

#include "gesture_quarter_flip.h"

void gesture_quarter_flip_init(gesture_quarter_flip_t *qf)
{
    gesture_quarter_flip_reset(qf);
}

void gesture_quarter_flip_reset(gesture_quarter_flip_t *qf)
{
    gesture_pose_tracker_reset(&qf->pose);
}

gesture_event_t gesture_quarter_flip_update(gesture_quarter_flip_t *qf, const gesture_frame_t *f)
{
    float angle, peak;
    if (gesture_pose_tracker_update(&qf->pose, f, &angle, &peak)
        && angle >= GD_QFLIP_MIN_ANGLE && angle <= GD_QFLIP_MAX_ANGLE && peak >= GD_QFLIP_MIN_PEAK_W)
    {
        return GESTURE_QUARTER_FLIP;
    }
    return GESTURE_NONE;
}
