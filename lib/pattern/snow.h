//
// snow.h
// Brenden Zounes
// 12/27/2026
//

#ifndef SNOW_H
#define SNOW_H
#include "led_control.h"
#include "gestures_common.h"
typedef struct 
{
    RGB base;
    RGB flake;
    float density;
    float fade;
    float spark[MAX_LED];
    float energy;
}snow_param_t;

void SnowInit(snow_param_t *params);
void SnowAdjustTempo(snow_param_t *params, float rot);
float SnowCalcChance(snow_param_t *params, gesture_frame_t *frame);
RGB SnowRender(snow_param_t *params, float chance, uint8_t idx);
#endif