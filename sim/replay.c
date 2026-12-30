//
// replay.c
// Feeds one recording through the real gesture engine. Used by
// client/gesture_analysis.py evaluate --firmware
//
// usage: replay recording.csv
// prints one line per sample: tap or shake event, hard shake, twist direction
//
#include "gestures_engine.h"
#include "esp_stub.h"

int main(int argc, char **argv)
{
    FILE *f = (argc == 2) ? fopen(argv[1], "r") : NULL;
    gesture_engine_t eng = {0};
    char line[512];
    if (f == NULL || fgets(line, sizeof(line), f) == NULL || init_gesture_engine(&eng) != GESTURE_OK)
    {
        fprintf(stderr, "replay: cannot start\n");
        return 1;
    }
    while (fgets(line, sizeof(line), f) != NULL)
    {
        // host_time,seq,ts, 6 raw values, then ax,ay,az,gx,gy,gz
        const char *p = line;
        int64_t ts = 0;
        for (int col = 0; col < 9; col++)
        {
            if (col == 2)
            {
                ts = strtoll(p, NULL, 10);
            }
            p = strchr(p, ',');
            if (p++ == NULL)
            {
                fprintf(stderr, "replay: bad line %s", line);
                return 1;
            }
        }
        mpu6050_acce_value_t a;
        mpu6050_gyro_value_t g;
        if (sscanf(p, "%f,%f,%f,%f,%f,%f", &a.acce_x, &a.acce_y, &a.acce_z, &g.gyro_x, &g.gyro_y, &g.gyro_z) != 6)
        {
            fprintf(stderr, "replay: bad line %s", line);
            return 1;
        }
        update_engine(&eng, &a, &g, ts);
        printf("%d %d %d\n", eng.gest >= GESTURE_SINGLE_TAP ? eng.gest : 0,
               eng.det->shake.hard && eng.det->shake.active, eng.det->twist.dir);
    }
    shutdown_engine(&eng);
    return 0;
}
