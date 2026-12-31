//
// pulse.h
// Brenden Zounes
// 12/30/2026
// Changes between colors at a set rate

#ifndef PULSE_H
#define PULSE_H
#include "palette.h"
#include "led_control.h"
#include "stdlib.h"

#define DEFAULT_BPM 60.0
#define SEC_PER_MIN 60.0
typedef struct 
{
    palette_t pal;
    float divsize;
    RGB cc;
    float phase;
    uint8_t pdx;
    float bpm;
}pulse_param_t;

void PulseInit(pulse_param_t *params);
void PulseUpdateBeat(pulse_param_t *params, float rot);
void PulseBeat(pulse_param_t *params, float step);
RGB PulseRenderColor(pulse_param_t *params);
void PulseUpdatePalette(palette_t pal, pulse_param_t *params);
#endif