// Host-side replay of recorded IMU data through the firmware gesture engine.
// Built and fed by replay.py. Input: "F <name>" starts a recording, followed by
// "ts ax ay az gx gy gz" lines. Output: "<name> <singles> <doubles> <shakes>".
#include "gestures_engine.h"

int main(void)
{
    char line[400], name[200] = "";
    gesture_engine_t eng;
    bool active = false;
    int singles = 0, doubles = 0, shakes = 0;
    while (true)
    {
        char *r = fgets(line, sizeof(line), stdin);
        if (r == NULL || line[0] == 'F')
        {
            if (active)
            {
                printf("%s %d %d %d\n", name, singles, doubles, shakes);
                shutdown_engine(&eng);
            }
            if (r == NULL)
            {
                return 0;
            }
            sscanf(line + 2, "%199s", name);
            if (init_gesture_engine(&eng) != GESTURE_OK)
            {
                return 1;
            }
            active = true;
            singles = doubles = shakes = 0;
            continue;
        }
        long long t;
        mpu6050_acce_value_t a;
        mpu6050_gyro_value_t g;
        if (sscanf(line, "%lld %f %f %f %f %f %f", &t, &a.acce_x, &a.acce_y, &a.acce_z,
                   &g.gyro_x, &g.gyro_y, &g.gyro_z) != 7)
        {
            return 1;
        }
        update_engine(&eng, &a, &g, t);
        singles += eng.gest == GESTURE_SINGLE_TAP;
        doubles += eng.gest == GESTURE_DOUBLE_TAP;
        shakes += eng.gest == GESTURE_SHAKE;
    }
}
