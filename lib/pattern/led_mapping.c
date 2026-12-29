//
// led_mapping.c
// Brenden Zounes
// 12/28/2026
//

#include "led_mapping.h"

void LMapInit(lmap_param_t *params)
{
    params->clr = (RGB){255,0,0};
    params->idx = 0;
}
void LMapUpdatePos(lmap_param_t *params, gesture_event_t gest)
{
    uint8_t ndx = params->idx;
    if (gest == GESTURE_SINGLE_TAP) // advance forward
    {
        if (ndx >= MAX_LED - 1)
        {
            ndx = 0;
        }
        else
        {
            ndx++;
        }
    }
    else if (gest == GESTURE_DOUBLE_TAP) // advance backwards
    {
        if (ndx <= 0)
        {
            ndx = MAX_LED - 1;
        }
        else
        {
            ndx--;
        }
    }
    params->idx = ndx; 
}

RGB LMapRender(lmap_param_t *params)
{
    return params->clr;
}

uint8_t LMapGetPos(lmap_param_t *params)
{
    return params->idx;
}

