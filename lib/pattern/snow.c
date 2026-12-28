//
// snow.c
// Brenden Zounes
// 12/27/2026
//

#include "snow.h"
#include <math.h>
#include <string.h>
#include "esp_random.h"

void SnowInit(snow_param_t *params)
{
    float temp[MAX_LED] = {0};
    params->base = (RGB){0, 20, 70};
    params->flake = (RGB){255,255,255};
    params->density = 0.04;
    params->fade = 0.92;
    params->energy = 0.0;
    memcpy(&params->spark, &temp, MAX_LED*sizeof(float));
}

void SnowAdjustTempo(snow_param_t *params, float rot)
{
    float temp = params->density += rot / 1000.0f;
    params->density = fminf(fmaxf(temp, 0.001), 1.0);
}
float SnowCalcChance(snow_param_t *params, gesture_frame_t *frame)
{
    float drive = fmaxf(0, (frame->gmag - 15.0f) / 200.0f) + fmaxf(0, (frame->jmag - 0.05f) / 0.08f);
    drive = fminf(drive, 1.0f);
    params->energy = fminf(params->energy + drive * frame->dt / 0.4f, 1.0f);
    params->energy *= expf(-frame->dt / 2.0f);
    return params->density * params->energy * params->energy;   
}

RGB SnowRender(snow_param_t *params, float chance, uint8_t idx)
{
    params->spark[idx] *= params->fade;
    if (roll_random_float(chance))
    {
        params->spark[idx] = 0.4f + 0.6f *(esp_random() % 100) / 100.0f;
    }
    return lerp(&params->base, &params->flake, params->spark[idx]);
}