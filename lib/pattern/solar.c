//
// solar.c
// Brenden Zounes
// 12/27/2026
//

#include "solar.h"
#include <math.h>

#define JMP_THRESH 0.1 // To calm down jitter of the object when moving

void SolarInit(solar_param_t *params)
{
    params->night = (RGB){0,0,25};
    params->day = (RGB){90, 160, 255};
    params->glow = (RGB){255, 90, 20};
    params->sunset = (RGB){255, 100, 50};
    params->sun = (RGB){255, 220, 40};
    params->period = 5000;
    params->phase = 0;
    params->moon = (RGB){200, 200, 200};
    params->sunset_angle_low = 75;
    params->sunset_angle_high = 105;
    params->up = (vec3){0, 0, 1};
    params->sdx = calc_closest((vec3){0, 0, 1});
    params->mdx = calc_closest((vec3){0, 0, -1});
    params->apex = 0;;
}
void SolarAdjustTempo(solar_param_t *params, float rot)
{
    params->period = fminf(fmaxf(params->period + rot*10.0f, 8.0f), 5000.0f);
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
    if (apex != params->apex)
    {
        //check if distance between is greater than the threshold
        float dist = calc_grav_distance(LED_GRAVITY[apex][0], LED_GRAVITY[apex][1], LED_GRAVITY[apex][2], params->apex);
        if (dist > JMP_THRESH)
        {
            params->apex = apex;
            params->up = (vec3){LED_GRAVITY[apex][0], LED_GRAVITY[apex][1], LED_GRAVITY[apex][2]};
        }
    }
    //params->up = (vec3){LED_GRAVITY[apex][0], LED_GRAVITY[apex][1], LED_GRAVITY[apex][2]};
}

float SolarCalcAngle(solar_param_t *params)
{
    float a = (2*3.14)*((float)params->phase/params->period);
    vec3 axis = {-params->up.y, params->up.x, 0};
    //rodrigues
    vec3 pos = rotate_vec3(params->up, axis, a);
    // calculate position of each led and determine if there are above of bellow the horizion
    params->sdx = calc_closest(pos);
    params->mdx = calc_closest((vec3){-pos.x, -pos.y, -pos.z});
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
    if (angle > params->sunset_angle_high)
    {
        //rendering moon
        if (idx == params->mdx)
        {
            return params->moon;
        }
    }
    else if (angle <= params->sunset_angle_low)
    {
        if(idx == params->sdx)
        {
            return params->sun;
        }
    }
    else
    {
        // inbetween so render both
        if (idx == params->sdx)
        {
            if (angle <= 90.0)
            {
                // transition sun to sunset color
                return lerp(&params->sun, &params->sunset, (angle - params->sunset_angle_low)/(90.0 - params->sunset_angle_low));
            }
        }
        else if (idx == params->mdx)
        {
            if (angle > 90.0)
            {
                // transition sun to sunset color
                return lerp(&params->moon, &params->sunset, (params->sunset_angle_high - angle)/(params->sunset_angle_high - 90.0));
            }
        }
    }
    return c;
}