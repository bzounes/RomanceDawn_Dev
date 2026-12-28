//
// fire.c
// Brenden Zounes
// 12/27/2026
//

#include "fire.h"
#include "grav_map.h"
#include "esp_random.h"

static inline int16_t min_int(int16_t a, int16_t b)
{
    return (a < b) ? a : b;
}

static inline int16_t max_int(int16_t a, int16_t b)
{
    return (a < b) ? b : a;
}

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

void FireAdjutsTempo(fire_param_t *params, int16_t rot)
{
    uint16_t temp = params->period + rot;
    params->period = min_int(max_int(temp, 50), 10000);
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
