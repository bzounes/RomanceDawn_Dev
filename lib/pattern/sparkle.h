//
// sparkle.h
// Brenden Zounes
// 12/27/2026
//

#ifndef SPARKLE_H
#define SPARKLE_H
#include "led_control.h"

typedef struct
{
    RGB base;
    float density;
    float fade;
    float spark[MAX_LED];
    float pos;
    float divsize;
    float phase;
    uint8_t pdx;
    palette_t pal;
    RGB cc;
}sparkle_param_t;

void SparkleInit(sparkle_param_t *params);
void SparkleAdjustTempo(sparkle_param_t *params, float rot);
RGB SparkelRender(sparkle_param_t *params, uint8_t idx);
RGB SparkleRenderPal(sparkle_param_t *params, uint8_t idx);
void SparkleUpdateColor(sparkle_param_t *params, float rot);
void SparkleUpdatePalette(palette_t pal, sparkle_param_t *params);
#endif