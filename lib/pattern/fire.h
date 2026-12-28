//
// fire.h
// Brenden Zounes
// 12/27/2026
//
#ifndef FIRE_H
#define FIRE_H
#include "stdlib.h"
#include "led_control.h"
#define FIRE_TEMPO_DEG 90.0f // twist that doubles or halves the flicker speed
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
void FireAdjutsTempo(fire_param_t *params, float rot);
RGB FireRender(fire_param_t *params, float upper, float mid, float dist);
#endif