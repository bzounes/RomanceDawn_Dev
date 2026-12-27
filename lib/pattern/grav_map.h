//
// grav_map.h
// Brenden Zounes
// 12/20/2026
//

#ifndef GRAV_MAP_H
#define GRAV_MAP_H
#include "led_control.h"
#include <stdint.h>
// emperically measured accelerometer mapping to LED index
static const float LED_GRAVITY[MAX_LED][3] = {
    {-0.00915f, 0.79015f, -0.66527f},  // LED 1
    {-0.03996f, 0.54218f, -0.90883f},  // LED 2
    {-0.08056f, 0.25344f, -1.04660f},  // LED 3
    {-0.11288f, -0.05217f, -1.08120f},  // LED 4
    {-0.11960f, -0.35257f, -1.02144f},  // LED 5
    {-0.11143f, -0.63459f, -0.85974f},  // LED 6
    {-0.08459f, -0.85548f, -0.60591f},  // LED 7
    {-0.05870f, -0.97900f, -0.31173f},  // LED 8
    {-0.03991f, -1.00308f, 0.00105f},  // LED 9
    {0.04924f, -0.93407f, 0.31544f},  // LED 10
    {0.09665f, -0.77227f, 0.58313f},  // LED 11
    {0.16104f, -0.52200f, 0.78980f},  // LED 12
    {0.14786f, -0.21392f, 0.91313f},  // LED 13
    {0.09838f, 0.10510f, 0.92853f},  // LED 14
    {0.08000f, 0.43895f, 0.82125f},  // LED 15
    {0.03517f, 0.69060f, 0.62786f},  // LED 16
    {0.02363f, 0.87601f, 0.36275f},  // LED 17
    {0.50366f, 0.73226f, 0.38589f},  // LED 18
    {0.60561f, 0.47419f, 0.59024f},  // LED 19
    {0.66770f, 0.19443f, 0.68032f},  // LED 20
    {0.68146f, -0.08757f, 0.69780f},  // LED 21
    {0.65393f, -0.39932f, 0.62269f},  // LED 22
    {0.57033f, -0.67779f, 0.45482f},  // LED 23
    {0.40125f, -0.89196f, 0.22782f},  // LED 24
    {0.49609f, -0.89998f, -0.05679f},  // LED 25
    {0.73861f, -0.72115f, -0.07656f},  // LED 26
    {0.92856f, -0.46283f, -0.07893f},  // LED 27
    {1.02414f, -0.16371f, -0.09188f},  // LED 28
    {1.02068f, 0.13634f, -0.13181f},  // LED 29
    {0.91866f, 0.44347f, -0.10684f},  // LED 30
    {0.71666f, 0.70788f, -0.07043f},  // LED 31
    {-0.12747f, 0.95426f, -0.08209f},  // LED 32
    {-0.47380f, 0.82813f, -0.08382f},  // LED 33
    {-0.75489f, 0.58162f, -0.06108f},  // LED 34
    {-0.91226f, 0.27717f, -0.06298f},  // LED 35
    {-0.95821f, -0.00094f, -0.05945f},  // LED 36
    {-0.91593f, -0.30724f, -0.03580f},  // LED 37
    {-0.78347f, -0.58011f, -0.01983f},  // LED 38
    {-0.56757f, -0.80066f, 0.03127f},  // LED 39
    {-0.41232f, -0.82998f, -0.43581f},  // LED 40
    {-0.46538f, -0.65703f, -0.66356f},  // LED 41
    {-0.55143f, -0.34063f, -0.82908f},  // LED 42
    {-0.56167f, -0.06811f, -0.88770f},  // LED 43
    {-0.50995f, 0.18201f, -0.89750f},  // LED 44
    {-0.36417f, 0.48413f, -0.84906f},  // LED 45
    {-0.13826f, 0.70320f, -0.74817f},  // LED 46
    {0.51155f, 0.56553f, -0.73137f},  // LED 47
    {0.63117f, 0.35789f, -0.79449f},  // LED 48
    {0.70868f, 0.09959f, -0.81879f},  // LED 49
    {0.73206f, -0.19568f, -0.78414f},  // LED 50
    {0.74016f, -0.44444f, -0.65088f},  // LED 51
    {0.55257f, -0.74565f, -0.52709f},  // LED 52
    {0.33326f, -0.93095f, -0.34536f},  // LED 53
    {-0.33059f, -0.89019f, 0.24086f},  // LED 54
    {-0.52100f, -0.63558f, 0.48150f},  // LED 55
    {-0.60058f, -0.33014f, 0.63582f},  // LED 56
    {-0.55840f, -0.03508f, 0.74013f},  // LED 57
    {-0.46122f, 0.23630f, 0.76538f},  // LED 58
    {-0.30358f, 0.51041f, 0.71250f},  // LED 59
    {-0.07549f, 0.74601f, 0.56209f},  // LED 60
};

typedef struct 
{
    uint8_t ldx;
    float distance;
} gravity_frame_t;

typedef struct
{
    float x;
    float y;
    float z;
} vec3;

float dot(vec3 a, vec3 b);
vec3 cross(vec3 a, vec3 b);
vec3 add(vec3 a, vec3 b);
vec3 mul(vec3 a, float k);
float mag(vec3 a);
vec3 rotate_vec3(vec3 v, vec3 axis, float angle);


float calc_grav_distance(const float x, const float y, const float z, uint8_t ldx);
uint8_t calc_apex(const float x, const float y, const float z);
uint8_t calc_closest(vec3 pos);
float calc_grav_angle_deg(vec3 pos, uint8_t ldx);
led_mask_t calc_in_range(const float x, const float y, const float z, float range);
led_mask_t calc_out_range(const float x, const float y, const float z, float range);
led_mask_t calc_within_range(const float x, const float y, const float z, float upper, float lower);


#endif