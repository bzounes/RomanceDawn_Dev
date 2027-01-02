//
// rotate.c
// Brenden Zounes
// 12/27/2026
//
#include "rotate.h"
#include "led_control.h"
#include "math.h"

void RotateInit(rotate_param_t *params)
{
    params->period = 20;
    params->phase = 0;
    params->pal = GetPalette(0);
}

void RotateAdjustTempo(rotate_param_t *params, float rot)
{
    params->period = fminf(fmaxf(params->period + rot/360.0, 5.0f), 500.0f);
}

RGB RotateUpdate(uint8_t pdx, uint8_t idx, size_t psize, const RGB *pal, int16_t cycle, float period)
{
    uint8_t tdx = pdx + idx;
    uint8_t ndx = tdx + 1;
    if (tdx >= psize)
    {
        tdx = tdx % psize;
    }
    if (ndx >= psize)
    {
        ndx = ndx % psize;
    }
    RGB bclr = pal[tdx];
    RGB nclr = pal[ndx];
    //ESP_LOGI("ROTATE","Pahse: %d tdx: %d ndx: %d idx: %d period: %d" , pdx, tdx, ndx, idx, params->period);
    return lerp(&bclr, &nclr, (1 - cos((cycle*3.14)/period))/2);
}

void RotateUpdatePalette(palette_t pal, rotate_param_t *params)
{
    params->pal = pal;
}