//
// grav_map.c
// Brenden Zounes
// 12/20/2026
//

#include "grav_map.h"
#include <math.h>

uint8_t calc_apex(const float x, const float y, const float z)
{
    uint8_t choice;
    float close = 9999999.9f;
    //iterate through map to find smallest distance
    for (uint8_t idx = 0; idx < MAX_LED; idx++)
    {
        float dist = sqrt(powf(x - LED_GRAVITY[idx][0],2) + powf(y - LED_GRAVITY[idx][1],2) + powf(z - LED_GRAVITY[idx][2],2));
        if(dist < close)
        {
            choice = idx;
            close = dist;
        } 
    }
    return choice;
}