//
// rotate.h
// Brenden Zounes
// 12/27/2026
//

#ifndef ROTATE_H
#define ROTATE_H
#include "stdlib.h"
#include "led_control.h"
#include "palette.h"

typedef struct 
{
    float period; // frames per color step
    uint8_t phase;
    palette_t pal;
}rotate_param_t;

void RotateInit(rotate_param_t *params);
void RotateAdjustTempo(rotate_param_t *params, float rot);
RGB RotateUpdate(uint8_t pdx, uint8_t idx, size_t psize, const RGB *pal, int16_t cycle, float period);
void RotateUpdatePalette(palette_t pal, rotate_param_t *params);
#endif