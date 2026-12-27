//
// pattern.h
// Brenden Zounes
// 12/18/2026
//

#include <stdlib.h>
#include "pattern.h"
#include "esp_log.h"



pattern_t *BuildFullPattern(void)
{
    uint8_t scene_count = 1;
    scene_t *pat = malloc(scene_count *sizeof(scene_t));
    if(pat == NULL)
    {
        return NULL;
    }
    uint8_t *arr = malloc(MAX_LED * sizeof(uint8_t));
    if(arr == NULL)
    {
        return NULL;
    }
    for(uint8_t idx = 0; idx < MAX_LED; idx++)
    {
        arr[idx] = idx;
    }
    scene_t temp_scene = {arr, MAX_LED};
    pat[0] = temp_scene;
    pattern_t *output = malloc(sizeof(pattern_t));
    if(output == NULL)
    {
        return NULL;
    }
    output->disp = true;
    output->pat = pat;
    output->pdx = 0;
    output->pmax = 1;
    output->pat_type = PATTERN_STATIC;
    output->params = NULL;
    output->name = PNAME_FULL;
    return output;
}

pattern_t *BuildFire(void)
{
    uint8_t scene_count = 1;
    scene_t *pat = malloc(scene_count*sizeof(scene_t));
    if (pat == NULL)
    {
        return NULL;
    }
    //all LEDs are active
    uint8_t *arr = malloc(MAX_LED*sizeof(scene_t));
    if (arr == NULL)
    {
        return NULL;
    }
    //populate
    for(uint8_t idx = 0; idx < MAX_LED; idx++)
    {
        arr[idx] = idx;
    }
    pat->active = arr;
    pat->size = MAX_LED;
    // This pattern is paramater and gravity driven. Create parameters
    fire_param_t *params = malloc(sizeof(fire_param_t));
    if (params == NULL)
    {
        return NULL;
    }
    // 3 segments range within apex - lower is less than mid
    RGB upper_color = {255,150,0};
    RGB mid_color = {255,72,0};
    RGB low_color = {255, 16, 0};
    RGB crackle_color = {255, 255, 255};
    params->upper = 0.8;
    params->mid = 1.5;
    params->uc = upper_color;
    params->mc = mid_color;
    params->lc = low_color;
    params->cc = crackle_color;
    params->crackle = 0.01;
    params->period = 5000;
    params->mag = 0.25;
    pattern_t *output = malloc(sizeof(pattern_t));
    if(output == NULL)
    {
        return NULL;
    }
    output->disp = true;
    output->pat = pat;
    output->pdx = 0;
    output->pmax = scene_count;
    output->pat_type = PATTERN_GRAVITY;
    output->params = (void *)params;
    output->name = PNAME_FIRE;
    return output;
}

pattern_t *BuildSoft(void)
{
    uint8_t scene_count = 1;
    scene_t *pat = malloc(scene_count *sizeof(scene_t));
    if(pat == NULL)
    {
        return NULL;
    }
    uint8_t *arr = malloc(MAX_LED * sizeof(uint8_t));
    if(arr == NULL)
    {
        return NULL;
    }
    for(uint8_t idx = 0; idx < MAX_LED; idx++)
    {
        arr[idx] = idx;
    }
    scene_t temp_scene = {arr, MAX_LED};
    pat[0] = temp_scene;
    pattern_t *output = malloc(sizeof(pattern_t));
    if(output == NULL)
    {
        return NULL;
    }
    soft_param_t *params = malloc(sizeof(soft_param_t));
    if (params == NULL)
    {
        return NULL;
    }
    params->pal = GetPalette(64);
    params->divsize = 360.0/params->pal.size;
    output->disp = true;
    output->pat = pat;
    output->pdx = 0;
    output->pmax = 1;
    output->pat_type = PATTERN_STATIC;
    output->params = NULL;
    output->params = (void *)params;
    output->name = PNAME_SOFT;
    return output;
}

pattern_t *BuildRotate(void)
{
    uint8_t scene_count = 1;
    scene_t *pat = malloc(scene_count *sizeof(scene_t));
    if(pat == NULL)
    {
        return NULL;
    }
    uint8_t *arr = malloc(MAX_LED * sizeof(uint8_t));
    if(arr == NULL)
    {
        return NULL;
    }
    for(uint8_t idx = 0; idx < MAX_LED; idx++)
    {
        arr[idx] = idx;
    }
    scene_t temp_scene = {arr, MAX_LED};
    pat[0] = temp_scene;
    pattern_t *output = malloc(sizeof(pattern_t));
    if(output == NULL)
    {
        return NULL;
    }
    rotate_param_t *params = malloc(sizeof(rotate_param_t));
    if (params == NULL)
    {
        return NULL;
    }
    params->period = 20;
    params->phase = 0;
    output->disp = true;
    output->pat = pat;
    output->pdx = 0;
    output->pmax = 1;
    output->pat_type = PATTERN_DYNAMIC;
    output->params = NULL;
    output->params = (void *)params;
    output->name = PNAME_ROTATE;
    return output;
}

pattern_t *BuildSnowGlobe(void)
{
    uint8_t scene_count = 1;
    scene_t *pat = malloc(scene_count *sizeof(scene_t));
    if(pat == NULL)
    {
        return NULL;
    }
    uint8_t *arr = malloc(MAX_LED * sizeof(uint8_t));
    if(arr == NULL)
    {
        return NULL;
    }
    for(uint8_t idx = 0; idx < MAX_LED; idx++)
    {
        arr[idx] = idx;
    }
    scene_t temp_scene = {arr, MAX_LED};
    pat[0] = temp_scene;
    pattern_t *output = malloc(sizeof(pattern_t));
    if(output == NULL)
    {
        return NULL;
    }
    snow_param_t *params = malloc(sizeof(snow_param_t));
    if (params == NULL)
    {
        return NULL;
    }
    float temp[MAX_LED] = {0};
    params->base = (RGB){0, 20, 70};
    params->flake = (RGB){255,255,255};
    params->density = 0.04;
    params->fade = 0.92;
    params->energy = 0.0;
    memcpy(&params->spark, &temp, MAX_LED*sizeof(float));

    output->disp = true;
    output->pat = pat;
    output->pdx = 0;
    output->pmax = 1;
    output->pat_type = PATTERN_PROCEDUAL;
    output->params = NULL;
    output->params = (void *)params;
    output->name = PNAME_SNOW_GLOBE;
    return output;
}

pattern_t *BuildSparkle(void)
{
    uint8_t scene_count = 1;
    scene_t *pat = malloc(scene_count *sizeof(scene_t));
    if(pat == NULL)
    {
        return NULL;
    }
    uint8_t *arr = malloc(MAX_LED * sizeof(uint8_t));
    if(arr == NULL)
    {
        return NULL;
    }
    for(uint8_t idx = 0; idx < MAX_LED; idx++)
    {
        arr[idx] = idx;
    }
    scene_t temp_scene = {arr, MAX_LED};
    pat[0] = temp_scene;
    pattern_t *output = malloc(sizeof(pattern_t));
    if(output == NULL)
    {
        return NULL;
    }
    sparkle_param_t *params = malloc(sizeof(sparkle_param_t));
    if (params == NULL)
    {
        return NULL;
    }
    float temp[MAX_LED] = {0};
    params->base = (RGB){0, 0, 0};
    params->density = 0.02;
    params->fade = 0.92;
    memcpy(&params->spark, &temp, MAX_LED*sizeof(float));

    output->disp = true;
    output->pat = pat;
    output->pdx = 0;
    output->pmax = 1;
    output->pat_type = PATTERN_PROCEDUAL;
    output->params = NULL;
    output->params = (void *)params;
    output->name = PNAME_SPARKLE;
    return output;
}

pattern_t *BuildSolarCycle(void)
{
    uint8_t scene_count = 1;
    scene_t *pat = malloc(scene_count *sizeof(scene_t));
    if(pat == NULL)
    {
        return NULL;
    }
    uint8_t *arr = malloc(MAX_LED * sizeof(uint8_t));
    if(arr == NULL)
    {
        return NULL;
    }
    for(uint8_t idx = 0; idx < MAX_LED; idx++)
    {
        arr[idx] = idx;
    }
    scene_t temp_scene = {arr, MAX_LED};
    pat[0] = temp_scene;
    pattern_t *output = malloc(sizeof(pattern_t));
    if(output == NULL)
    {
        return NULL;
    }
    solar_param_t *params = malloc(sizeof(solar_param_t));
    if (params == NULL)
    {
        return NULL;
    }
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
    

    output->disp = true;
    output->pat = pat;
    output->pdx = 0;
    output->pmax = 1;
    output->pat_type = PATTERN_TIME;
    output->params = NULL;
    output->params = (void *)params;
    output->name = PNAME_SOLAR;
    return output;
}

pattern_t *BuildLogPose(void)
{
    uint8_t scene_count = 1;
    scene_t *pat = malloc(scene_count *sizeof(scene_t));
    if(pat == NULL)
    {
        return NULL;
    }
    uint8_t *arr = malloc(MAX_LED * sizeof(uint8_t));
    if(arr == NULL)
    {
        return NULL;
    }
    for(uint8_t idx = 0; idx < MAX_LED; idx++)
    {
        arr[idx] = idx;
    }
    scene_t temp_scene = {arr, MAX_LED};
    pat[0] = temp_scene;
    pattern_t *output = malloc(sizeof(pattern_t));
    if(output == NULL)
    {
        return NULL;
    }
    log_pose_param_t *params = malloc(sizeof(log_pose_param_t));
    if (params == NULL)
    {
        return NULL;
    }
    LogPoseInit(params);

    output->disp = true;
    output->pat = pat;
    output->pdx = 0;
    output->pmax = 1;
    output->pat_type = PATTERN_PROCEDUAL;
    output->params = (void *)params;
    output->name = PNAME_LOG_POSE;
    return output;
}