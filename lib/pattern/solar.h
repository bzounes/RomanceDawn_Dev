//
// solar.h
// Brenden Zounes
// 12/27/2026
//

#ifndef SOLAR_H
#define SOLAR_H
#include "stdlib.h"
#include "led_control.h"
#include "grav_map.h"
#include "gestures_engine.h"

typedef struct 
{
    RGB night;
    RGB day;
    RGB glow;
    RGB sunset;
    RGB sun;
    RGB moon;
    vec3 up;
    float period;
    int16_t phase;
    float sunset_angle_high;
    float sunset_angle_low;
    vec3 pos;
    float weight[MAX_LED];
    uint8_t apex;
}solar_param_t;

void SolarInit(solar_param_t *params);
void SolarAdjustTempo(solar_param_t *params, float rot);
void SolarCalcApex(solar_param_t *params, gesture_frame_t *frame);
float SolarCalcAngle(solar_param_t *params);
RGB SolarBackgroundColor(solar_param_t *params, float angle);
RGB SolarRenderScene(solar_param_t *params, float angle, RGB c, uint8_t idx);
void SolarCalcWeights(solar_param_t *params, float angle);
#endif