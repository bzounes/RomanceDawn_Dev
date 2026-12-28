//
// sparkle.c
// Brenden Zounes
// 12/27/2026
//

#include "sparkle.h"
#include "math.h"
#include <string.h>
#include "esp_random.h"
#include "palette.h"

void SparkleInit(sparkle_param_t *params)
{
    float temp[MAX_LED] = {0};
    params->base = (RGB){0, 0, 0};
    params->density = 0.02;
    params->fade = 0.92;
    params->pal = GetPalette(0);
    params->divsize = 360.0/params->pal.size;
    params->cc = (params->pal.pal[0]);
    params->pos = 0.0;
    params->phase = 0.0;
    params->pdx = 0;
    memcpy(&params->spark, &temp, MAX_LED*sizeof(float));   
}

void SparkleAdjustTempo(sparkle_param_t *params, float rot)
{
    float temp = params->density += rot / 1000.0f;
    params->density = fminf(fmaxf(temp, 0.001), 1.0);
}

RGB SparkelRender(sparkle_param_t *params, uint8_t idx)
{
    const RGB *target;
    if (params->pdx >= params->pal.size - 1)
    {
        target = &(params->pal.pal[0]);
    }
    else
    {
       target = &(params->pal.pal)[params->pdx + 1];
    }
    RGB clr = lerp(&(params->cc), target, params->phase);   
    params->spark[idx] *= params->fade;
    if (roll_random_float(params->density))
    {
        params->spark[idx] = (esp_random() % 100) / 100.0f;
    }
    return lerp(&params->base, &clr, params->spark[idx]);
}

RGB SparkleRenderPal(sparkle_param_t *params, uint8_t idx)
{
    uint8_t roll = idx%params->pal.size; 
    params->cc = params->pal.pal[roll];
    const RGB *target;
    if (params->pdx >= params->pal.size - 1)
    {
        target = &(params->pal.pal[0]);
    }
    else
    {
       target = &(params->pal.pal)[params->pdx + 1];
    }
    RGB clr = lerp(&(params->cc), target, params->phase);   
    params->spark[idx] *= params->fade;
    if (roll_random_float(params->density))
    {
        params->spark[idx] = (esp_random() % 100) / 100.0f;
    }
    return lerp(&params->base, &clr, params->spark[idx]);    
}

void SparkleUpdateColor(sparkle_param_t *params, float rot)
{
    float new_pos = params->pos + rot;
    while (new_pos >= 360.0)
    {
        new_pos -= 360.0;
    }
    while(new_pos < 0)
    {
        new_pos += 360.0;
    }
    if (new_pos >= 360.0) // a tiny negative position rounds up to 360
    {
        new_pos = 0.0;
    }
    params->pdx = (uint8_t)(new_pos/params->divsize);
    params->phase = (new_pos / params->divsize) - (float)params->pdx;
    params->pos = new_pos;
    params->cc = (params->pal.pal[params->pdx]);
}

void SparkleUpdatePalette(palette_t pal, sparkle_param_t *params)
{
    params->pal = pal;
    params->divsize = 360.0/params->pal.size;
    SparkleUpdateColor(params, 0.0f); // pick the current color from the new palette
}