//
// fire.h
// Brenden Zounes
// 12/27/2026
//
#ifndef FIRE_H
#define FIRE_H
#include "led_control.h"
#include "gestures_engine.h"

typedef struct
{
    float upper; // Upper range
    float mid; // Middle range
    RGB uc; // upper color
    RGB mc; // middle color
    RGB lc; // lower color
    RGB cc; // crackle color
    float crackle; // crackle chance
    float period; // how many cycles for the pattern to refresh
    float mag; //threshold deviation magnitude
} fire_param_t;

void FireInit(fire_param_t *params);
void FireAdjutsTempo(fire_param_t *params, int16_t rot);
RGB FireRender(fire_param_t *params, float upper, float mid, float dist);
#endif