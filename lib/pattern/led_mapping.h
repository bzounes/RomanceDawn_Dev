//
// led_mapping.h
// Brenden Zounes
// 12/29/2026
//

#ifndef LED_MAPPING_H
#define LED_MAPPING_H
#include "led_control.h"
#include "stdlib.h"
#include "gestures_common.h"
typedef struct 
{
    RGB clr;
    uint8_t idx;
}lmap_param_t;

void LMapInit(lmap_param_t *params);
void LMapUpdatePos(lmap_param_t *params, gesture_event_t gest);
RGB LMapRender(lmap_param_t *params);
uint8_t LMapGetPos(lmap_param_t *params);
#endif
