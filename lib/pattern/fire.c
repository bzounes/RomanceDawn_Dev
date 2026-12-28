//
// fire.c
// Brenden Zounes
// 12/27/2026
//

#include "fire.h"
#include "grav_map.h"
#include "esp_random.h"
#include <math.h>

void FireInit(fire_param_t *params)
{
    RGB upper_color = {255,150,0};
    RGB mid_color = {255,72,0};
    RGB low_color = {255, 16, 0};
    RGB crackle_color = {255, 255, 255};
    params->upper = 0.8;
    params->mid = 1.5;
    params->uc = upper_color;
    params->mc = mid_color;
    params->lc = low_color;
    params->cc = crackle_color;
    params->crackle = 0.01;
    params->period = 5000.0;
    params->mag = 0.25;
}

void FireAdjutsTempo(fire_param_t *params, float rot)
{
    // scale instead of add, so a twist feels the same at any speed
    float period = params->period * exp2f(rot / FIRE_TEMPO_DEG);
    params->period = fminf(fmaxf(period, 50.0f), 10000.0f);
}

RGB FireRender(fire_param_t *params, float upper, float mid, float dist)
{
    if (dist <= upper)
    {
        return roll_random_float(params->crackle) ? RGBlend(params->uc, params->cc, esp_random() % 100) : params->uc;
    }
    else if (dist <= mid && dist > upper)
    {
        return params->mc;
    }
    else
    {     
        return params->lc;
    }
} 
