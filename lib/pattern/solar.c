//
// solar.c
// Brenden Zounes
// 12/27/2026
//

#include "solar.h"
#include <math.h>

#define APEX_MARGIN 0.05f // new LED must be this much closer to up before switching
#define APEX_NONE 255
#define BODY_RADIUS_COS 0.8192f // cos(35 deg)


void SolarInit(solar_param_t *params)
{
    params->night = (RGB){0,0,25};
    params->day = (RGB){90, 160, 255};
    params->glow = (RGB){255, 90, 20};
    params->sunset = (RGB){255, 100, 50};
    params->sun = (RGB){255, 220, 40};
    params->period = 2500;
    params->phase = 0;
    params->moon = (RGB){200, 200, 200};
    params->sunset_angle_low = 70;
    params->sunset_angle_high = 110;
    params->up = (vec3){0, 0, 1};
    params->apex = APEX_NONE;
}
void SolarAdjustTempo(solar_param_t *params, float rot)
{
    params->period = fminf(fmaxf(params->period + rot*10.0f, 50.0f), 5000.0f);
}

void SolarCalcApex(solar_param_t *params, gesture_frame_t *frame)
{
    uint8_t apex;
    float dist = 9999.9f;
    // calculate apex led based on gravity
    for (uint8_t idx = 0; idx < MAX_LED; idx++)
    {
        float newdist = calc_grav_distance(frame->g[0], frame->g[1], frame->g[2], idx);
        if(newdist < dist)
        {
            dist = newdist;
            apex = idx;
        }
    }
    //update apex
    if (params->apex != APEX_NONE)
    {
        //check if distance between is greater than the threshold
        float adist = calc_grav_distance(frame->g[0], frame->g[1], frame->g[2], params->apex);
        if (adist - dist < APEX_MARGIN)
        {
            return;
        }
    }
    params->apex = apex;
    params->up = (vec3){LED_GRAVITY[apex][0], LED_GRAVITY[apex][1], LED_GRAVITY[apex][2]};
}

float SolarCalcAngle(solar_param_t *params)
{
    float a = (2*3.14)*((float)params->phase/params->period);
    float s = sqrtf(params->up.x*params->up.x + params->up.y*params->up.y);
    vec3 axis = s > 0.001f ? (vec3){-params->up.y/s, params->up.x/s, 0} : (vec3){1, 0, 0};
    //rodrigues
    vec3 pos = rotate_vec3(params->up, axis, a);
    // calculate position of each led and determine if there are above of bellow the horizion
    params->pos = pos;
    return calc_grav_angle_deg(pos, params->up); // position angle relative to sun     
}

RGB SolarBackgroundColor(solar_param_t *params, float angle)
{
    RGB c;
    // render background color
    if (angle <= params->sunset_angle_low)
    {
        //day time
        c = params->day;
    }
    else if (angle > params->sunset_angle_high)
    {
        //night time
        c = params->night;
    }
    else
    {
        if (angle < 90.0)
        {
            c = lerp(&params->day, &params->sunset, (angle - params->sunset_angle_low)/(90.0 - params->sunset_angle_low));
        }
        else
        {
            float p = (params->sunset_angle_high - angle)/(params->sunset_angle_high - 90.0);
            c = lerp(&params->night, &params->sunset, p);
        }
    }
    return c;
}

RGB SolarRenderScene(solar_param_t *params, float angle, RGB c, uint8_t idx)
{
    RGB body;
    if (angle <= 90.0f)
    {
        float t = (angle - params->sunset_angle_low)/(90.0f - params->sunset_angle_low);
        body = lerp(&params->sun, &params->sunset, fmaxf(t, 0.0f));
    }
    else
    {
        float t = (params->sunset_angle_high - angle)/(params->sunset_angle_high - 90.0f);
        body = lerp(&params->moon, &params->sunset, fmaxf(t, 0.0f));
    }
    return lerp(&c, &body, params->weight[idx]);
}

void SolarCalcWeights(solar_param_t *params, float angle)
{
    // the moon is opposite the sun
    vec3 body = (angle <= 90.0f) ? params->pos : mul(params->pos, -1.0f);
    float peak = 0.0f;
    for (uint8_t idx = 0; idx < MAX_LED; idx++)
    {
        vec3 led = {LED_GRAVITY[idx][0], LED_GRAVITY[idx][1], LED_GRAVITY[idx][2]};
        float t = (dot(led, body) - BODY_RADIUS_COS)/(1.0f - BODY_RADIUS_COS);
        t = fminf(fmaxf(t, 0.0f), 1.0f);
        t = t*t*(3.0f - 2.0f*t); // ease in and out
        params->weight[idx] = t;
        peak = fmaxf(peak, t);
    }
    // keep the brightest LED at full, so the sun doesn't dim between LEDs
    for (uint8_t idx = 0; peak > 0.0f && idx < MAX_LED; idx++)
        params->weight[idx] /= peak;
}