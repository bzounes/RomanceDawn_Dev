//
// full.h
// Brenden Zounes
// 12/27/2026
//

#ifndef FULL_H
#define FULL_H
#include "palette.h"
#include "led_control.h"
#include "stdlib.h"
typedef struct 
{
    palette_t pal;
    float divsize;
    RGB cc;
    float pos;
    float phase;
    uint8_t pdx;
}full_param_t;

void FullInit(full_param_t *params);
void FullUpdateColor(full_param_t *params, float rot);
RGB FullRenderColor(full_param_t *params);
void FullUpdatePalette(palette_t pal, full_param_t *params);
#endif