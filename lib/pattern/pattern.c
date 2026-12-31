//
// pattern.h
// Brenden Zounes
// 12/18/2026
//

#include <stdlib.h>
#include "pattern.h"
#include "esp_log.h"

pattern_t **BuildAllPatterns(void)
{
    // construct array
    pattern_t **arr = malloc(PATTERN_COUNT*sizeof(pattern_t *));
    if (arr == NULL)
    {
        return NULL;
    }
    // construct individual patterns checking if successful
    pattern_t *full = BuildFullPattern();
    if (full == NULL)
    {
        return NULL;
    }
    pattern_t *fire = BuildFire();
    if (fire == NULL)
    {
        return NULL;
    }
    pattern_t *rotate = BuildRotate();
    if (rotate == NULL)
    {
        return NULL;
    }
    pattern_t *snow = BuildSnowGlobe();
    if (snow == NULL)
    {
        return NULL;
    }
    pattern_t *sparkle = BuildSparkle();
    if (sparkle == NULL)
    {
        return NULL;
    }
    pattern_t *solar = BuildSolarCycle();
    if (solar == NULL)
    {
        return NULL;
    }
    pattern_t *log_pose = BuildLogPose();
    if (log_pose == NULL)
    {
        return NULL;
    }
    pattern_t *pulse = BuildPulse();
    if (pulse == NULL)
    {
        return NULL;
    }
#if ENABLE_DEBUG_PATTERN
    pattern_t *lmap = BuildLMap();
    if (lmap == NULL)
    {
        return NULL;
    }
    // assemble array
    arr[0] = lmap;
    arr[1] = full;
    arr[2] = fire;
    arr[3] = rotate;
    arr[4] = snow;
    arr[5] = sparkle;
    arr[6] = solar;
    arr[7] = log_pose;
    arr[8] = pulse;
#else
    arr[0] = full;
    arr[1] = fire;
    arr[2] = rotate;
    arr[3] = snow;
    arr[4] = sparkle;
    arr[5] = solar;
    arr[6] = log_pose;
    arr[7] = pulse;
#endif
    return arr;
}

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

    full_param_t *params = malloc(sizeof(full_param_t));
    if (params == NULL)
    {
        return NULL;
    }
    FullInit(params);

    output->disp = true;
    output->pat = pat;
    output->pdx = 0;
    output->pmax = 1;
    output->pat_type = PATTERN_STATIC;
    output->params = (void *)params;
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
    FireInit(params);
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
    RotateInit(params);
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
    SnowInit(params);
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
    SparkleInit(params);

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
    SolarInit(params);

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

pattern_t *BuildLMap(void)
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
    lmap_param_t *params = malloc(sizeof(lmap_param_t));
    if (params == NULL)
    {
        return NULL;
    }
    LMapInit(params);

    output->disp = true;
    output->pat = pat;
    output->pdx = 0;
    output->pmax = 1;
    output->pat_type = PATTERN_DYNAMIC;
    output->params = (void *)params;
    output->name = PNAME_LED_MAP;
    return output;
}

pattern_t *BuildPulse(void)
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
    pulse_param_t *params = malloc(sizeof(pulse_param_t));
    if (params == NULL)
    {
        return NULL;
    }
    PulseInit(params);

    output->disp = true;
    output->pat = pat;
    output->pdx = 0;
    output->pmax = 1;
    output->pat_type = PATTERN_DYNAMIC;
    output->params = (void *)params;
    output->name = PNAME_PULSE;
    return output;
}
