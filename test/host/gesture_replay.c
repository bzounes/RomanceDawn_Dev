//
// gesture_replay.c
// Host-side test: replays logged CSV files (client/data/*/*.csv) through the
// gesture library exactly as the firmware would and prints the events.
//
// Build & run (from the repository root):
//   make -C test/host
//   ./test/host/gesture_replay client/data/Single_Tap/Single_Tap_1.csv ...
// Output (one line per event):  <file>,<sample>,<t_s>,<EVENT>
//

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "gesture_engine.h"

static int parse_row(char *line, long long *ts, float acc[3], float gyr[3])
{
    // host_time,seq,ts,rax,ray,raz,rgx,rgy,rgz,ax,ay,az,gx,gy,gz
    char *fields[16];
    int nf = 0;
    char *p = line;
    fields[nf++] = p;
    while (*p && nf < 16)
    {
        if (*p == ',') { *p = '\0'; fields[nf++] = p + 1; }
        p++;
    }
    if (nf < 15) return 0;
    *ts = atoll(fields[2]);
    for (int c = 0; c < 3; c++)
    {
        acc[c] = strtof(fields[9 + c], NULL);
        gyr[c] = strtof(fields[12 + c], NULL);
    }
    return 1;
}

int main(int argc, char **argv)
{
    if (argc < 2)
    {
        fprintf(stderr, "usage: %s file.csv [file.csv ...]\n", argv[0]);
        return 2;
    }
    static char line[1024];
    for (int i = 1; i < argc; i++)
    {
        FILE *fp = fopen(argv[i], "r");
        if (!fp) { perror(argv[i]); return 1; }
        gesture_engine_t eng;
        gesture_engine_init(&eng, NULL);
        long long ts0 = -1;
        int header = 1;
        while (fgets(line, sizeof line, fp))
        {
            if (header) { header = 0; continue; }
            long long ts;
            float acc[3], gyr[3];
            if (!parse_row(line, &ts, acc, gyr)) continue;
            if (ts0 < 0) ts0 = ts;
            gesture_event_t ev[GESTURE_MAX_EVENTS];
            uint8_t n = gesture_engine_update(&eng, (int64_t)ts, acc, gyr, ev);
            for (uint8_t k = 0; k < n; k++)
                printf("%s,%d,%.3f,%s\n", argv[i], (int)eng.frame.n, (double)(ts - ts0) * 1e-6, gesture_event_name(ev[k]));
        }
        fclose(fp);
    }
    return 0;
}
