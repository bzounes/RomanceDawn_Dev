//
// grav_map.c
// Brenden Zounes
// 12/20/2026
//

#include "grav_map.h"
#include <math.h>
#include "esp_log.h"

float dot(vec3 a, vec3 b)
{
    return a.x*b.x + a.y*b.y + a.z*b.z;
}
vec3 add(vec3 a, vec3 b)
{
    return (vec3){a.x+b.x, a.y+b.y, a.z+b.z};
}
vec3 mul(vec3 a, float k)
{
    return (vec3){a.x*k, a.y*k, a.z*k};
}

vec3 cross(vec3 a, vec3 b)
{
    return (vec3){a.y*b.z - a.z*b.y, a.z*b.x - a.x*b.z, a.x*b.y - a.y*b.x};
}

float mag(vec3 a)
{
    return sqrtf(powf(a.x,2) + powf(a.y,2) + powf(a.z,2));
}

// Rodrigues rotation of v around the unit vector axis
vec3 rotate_vec3(vec3 v, vec3 axis, float angle)
{
    float c = cosf(angle);
    vec3 out = add(mul(v, c), mul(cross(axis, v), sinf(angle)));
    return add(out, mul(axis, dot(axis, v) * (1.0f - c)));
}

float calc_grav_angle_deg(vec3 pos, uint8_t ldx)
{
    vec3 up = {LED_GRAVITY[ldx][0], LED_GRAVITY[ldx][1], LED_GRAVITY[ldx][2]};
    return acosf(dot(up, pos) / (mag(up) * mag(pos))) * 180.0f / 3.14159265f;
}

float calc_grav_distance(const float x, const float y, const float z, uint8_t ldx)
{
    return sqrt(powf(x - LED_GRAVITY[ldx][0],2) + powf(y - LED_GRAVITY[ldx][1],2) + powf(z - LED_GRAVITY[ldx][2],2));
}

uint8_t calc_closest(vec3 pos)
{
    uint8_t choice;
    float close = 9999999.9f;
    //iterate through map to find smallest distance
    for (uint8_t idx = 0; idx < MAX_LED; idx++)
    {
        float dist = sqrt(powf(pos.x - LED_GRAVITY[idx][0],2) + powf(pos.y - LED_GRAVITY[idx][1],2) + powf(pos.z - LED_GRAVITY[idx][2],2));
        if(dist < close)
        {
            choice = idx;
            close = dist;
        } 
    }
    return choice;   
}

uint8_t calc_apex(const float x, const float y, const float z)
{
    uint8_t choice;
    float close = 9999999.9f;
    //iterate through map to find smallest distance
    for (uint8_t idx = 0; idx < MAX_LED; idx++)
    {
        float dist = sqrt(powf(x - LED_GRAVITY[idx][0],2) + powf(y - LED_GRAVITY[idx][1],2) + powf(z - LED_GRAVITY[idx][2],2));
        if(dist < close)
        {
            choice = idx;
            close = dist;
        } 
    }
    return choice;
}

led_mask_t calc_in_range(const float x, const float y, const float z, float range)
{
    led_mask_t output = 0;
    output &= LED_MASK_ALL; //Initalize all off
    ESP_LOGI("GRAV","Verify: 0x%016" PRIx64, output);
    uint8_t choice = calc_apex(x,y,z);
    //iterate through map to find smallest distance within a range
    for (unsigned idx = 0; idx < MAX_LED; idx++)
    {
        float dist = sqrt(powf(LED_GRAVITY[choice][0] - LED_GRAVITY[idx][0],2) + powf(LED_GRAVITY[choice][1] - LED_GRAVITY[idx][1],2) + powf(LED_GRAVITY[choice][2] - LED_GRAVITY[idx][2],2));
        if(dist < range)
        {
            ESP_LOGI("GRAV","Turning on LED: %u", idx);
            output = led_on(output, idx);
        } 
        
    }
    ESP_LOGI("GRAV","Returning: 0x%016" PRIx64, output);
    return output;
}

led_mask_t calc_out_range(const float x, const float y, const float z, float range)
{
    led_mask_t output = 0;
    output &= LED_MASK_ALL; //Initalize all off
    ESP_LOGI("GRAV","Verify: 0x%016" PRIx64, output);
    uint8_t choice = calc_apex(x,y,z);
    //iterate through map to find smallest distance within a range
    for (unsigned idx = 0; idx < MAX_LED; idx++)
    {
        float dist = sqrt(powf(LED_GRAVITY[choice][0] - LED_GRAVITY[idx][0],2) + powf(LED_GRAVITY[choice][1] - LED_GRAVITY[idx][1],2) + powf(LED_GRAVITY[choice][2] - LED_GRAVITY[idx][2],2));
        if(dist > range)
        {
            ESP_LOGI("GRAV","Turning on LED: %u", idx);
            output = led_on(output, idx);
        } 
        
    }
    ESP_LOGI("GRAV","Returning: 0x%016" PRIx64, output);
    return output;
}

led_mask_t calc_within_range(const float x, const float y, const float z, float upper, float lower)
{
    led_mask_t output = 0;
    output &= LED_MASK_ALL; //Initalize all off
    ESP_LOGI("GRAV","Verify: 0x%016" PRIx64, output);
    uint8_t choice = calc_apex(x,y,z);
    //iterate through map to find smallest distance within a range
    for (unsigned idx = 0; idx < MAX_LED; idx++)
    {
        float dist = sqrt(powf(LED_GRAVITY[choice][0] - LED_GRAVITY[idx][0],2) + powf(LED_GRAVITY[choice][1] - LED_GRAVITY[idx][1],2) + powf(LED_GRAVITY[choice][2] - LED_GRAVITY[idx][2],2));
        if(dist <= lower && dist >= upper)
        {
            ESP_LOGI("GRAV","Turning on LED: %u", idx);
            output = led_on(output, idx);
        } 
        
    }
    ESP_LOGI("GRAV","Returning: 0x%016" PRIx64, output);
    return output;
}