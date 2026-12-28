//
// full.c
// Brenden Zounes
// 12/27/2026
//

#include "full.h"
#include "esp_log.h"
void FullInit(full_param_t *params)
{
    params->pal = GetPalette(0);
    params->divsize = 360.0/params->pal.size;
    params->cc = (params->pal.pal[0]);
    params->pos = 0.0;
    params->phase = 0.0;
    params->pdx = 0;
}
void FullUpdateColor(full_param_t *params, float rot)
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
    params->pdx = (int)(new_pos/params->divsize);
    params->phase = (new_pos / params->divsize) - (float)params->pdx;
    params->pos = new_pos;
    params->cc = (params->pal.pal[params->pdx]);
    //ESP_LOGI("FULL","PDX: %d, Phase: %.2f, Pos: %.2f", params->pdx, params->phase, params->pos);
}

RGB FullRenderColor(full_param_t *params)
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
    return lerp(&(params->cc), target, params->phase);   
}

void FullUpdatePalette(palette_t pal, full_param_t *params)
{
    params->pal = pal;
    params->divsize = 360.0/params->pal.size;
    FullUpdateColor(params, 0.0f); // pick the current color from the new palette
}

