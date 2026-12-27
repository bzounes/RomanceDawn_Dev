//
// pattern.h
// Brenden Zounes
// 12/18/2026
//
#ifndef PATTERN_H
#define PATTERN_H

#include <inttypes.h>
#include <stdio.h>
#include "led_control.h"
#include "palette.h"
#include "grav_map.h"
#include "log_pose.h"

typedef struct
{
    float upper; // Upper range
    float mid; // Middle range
    RGB uc; // upper color
    RGB mc; // middle color
    RGB lc; // lower color
    RGB cc; // crackle color
    float crackle; // crackle chance
    int16_t period; // how many cycles for the pattern to refresh
    float mag; //threshold deviation magnitude
} fire_param_t;

typedef struct 
{
    palette_t pal;
    float divsize;
}soft_param_t;

typedef struct 
{
    int16_t period;
    uint8_t phase;
}rotate_param_t;

typedef struct 
{
    RGB base;
    RGB flake;
    float density;
    float fade;
    float spark[MAX_LED];
    float energy;
}snow_param_t;

typedef struct
{
    RGB base;
    float density;
    float fade;
    float spark[MAX_LED];
}sparkle_param_t;

typedef struct 
{
    RGB night;
    RGB day;
    RGB glow;
    RGB sunset;
    RGB sun;
    RGB moon;
    vec3 up;
    int16_t period;
    int16_t phase;
    float sunset_angle_high;
    float sunset_angle_low;
}solar_param_t;


pattern_t *BuildFullPattern(void);
pattern_t *BuildFire(void);
pattern_t *BuildSoft(void);
pattern_t *BuildRotate(void);
pattern_t *BuildSnowGlobe(void);
pattern_t *BuildSparkle(void);
pattern_t *BuildSolarCycle(void);
pattern_t *BuildLogPose(void);

#endif 
