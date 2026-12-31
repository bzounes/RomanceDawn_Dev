//
// pulse.c
// Brenden Zounes
// 12/30/2026
//

#include "pulse.h"
#include <math.h>
#include "esp_log.h"

void PulseInit(pulse_param_t *params)
{
    params->pal = GetPalette(0);
    params->divsize = 360.0/params->pal.size;
    params->cc = (params->pal.pal[0]);
    params->phase = 0.0;
    params->pdx = 0;
    params->bpm = DEFAULT_BPM; // phase / min
}

void PulseUpdateBeat(pulse_param_t *params, float rot)
{
    params->bpm = fminf(fmaxf(params->bpm + rot, 10.0f), 200.0f);
}

// step == ms delta between
void PulseBeat(pulse_param_t *params, float step)
{
    params->phase += (float)(params->bpm/SEC_PER_MIN) * step;
    while(params->phase >= 1.0)
    {
        params->pdx++;
        params->phase--;
        if (params->pdx >= params->pal.size)
        {
            params->pdx = 0;
        }
        if(params-> phase < 0.0)
        {
            params->phase = 0;
        }
    }
}

RGB PulseRenderColor(pulse_param_t *params)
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
    return lerp(&(params->pal.pal[params->pdx]), target, params->phase);
}

void PulseUpdatePalette(palette_t pal, pulse_param_t *params)
{
    params->pal = pal;
    if (params->pdx >= pal.size)
    {
        params->pdx = 0;
    }
}
