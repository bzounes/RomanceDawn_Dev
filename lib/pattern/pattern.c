//
// pattern.h
// Brenden Zounes
// 12/18/2026
//

#include <stdlib.h>
#include "pattern.h"
#include "esp_log.h"

static uint8_t led_segs[8][2] = {
    {LED_S2_START,LED_S2_END},
    {LED_S8_START,LED_S8_END},
    {LED_S5_START,LED_S5_END},
    {LED_S6_START,LED_S6_END},
    {LED_S1_START,LED_S1_END},
    {LED_S7_START,LED_S7_END},
    {LED_S4_START,LED_S4_END},
    {LED_S3_START,LED_S3_END},
};

pattern_t *BuildChasePattern(void)
{
    uint8_t len = 3;
    uint8_t scene_count = 2*(MAX_LED - len);
    scene_t *pat = malloc(scene_count *sizeof(scene_t));
    if(pat == NULL)
    {
        return NULL;
    }
    uint8_t pdx = 0;
    //forward direction
    for(uint8_t idx = len - 1; idx < MAX_LED; idx++)
    {
        
        uint8_t *temp_arr = malloc(len * sizeof(uint8_t));
        if (temp_arr == NULL)
        {
            return NULL;
        }
        for(uint8_t jdx = 0; jdx < len; jdx++)
        {
            temp_arr[jdx] = idx - (len - (jdx+1));
        }
        scene_t temp_scene = {temp_arr, len};
        pat[pdx] = temp_scene;
        pat[scene_count - (1+pdx)] = temp_scene;
        ESP_LOGI("CHASE","PDX Forward = %d, PDX Backwards = %d", pdx, scene_count - (1+pdx));
        pdx++;
    }
    pattern_t *output = malloc(sizeof(pattern_t));
    if(output == NULL)
    {
        return NULL;
    }
    output->disp = true;
    output->pat = pat;
    output->pdx = 0;
    output->pmax = scene_count;
    output->pat_type = PATTERN_DYNAMIC;
    output->params = NULL;
    return output;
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
    output->disp = true;
    output->pat = pat;
    output->pdx = 0;
    output->pmax = 1;
    output->pat_type = PATTERN_STATIC;
    output->params = NULL;
    return output;
}

pattern_t *BuildSegRotationCW(void)
{
    uint8_t scene_count = 8;
    scene_t *pat = malloc(scene_count*sizeof(scene_t));
    if(pat == NULL)
    {
        return NULL;
    }
    for (uint8_t seg = 0; seg < scene_count; seg++)
    {
        uint8_t seg_size = (led_segs[seg][1] - led_segs[seg][0] + 1);
        uint8_t *arr = malloc(seg_size * sizeof(uint8_t));
        if(arr == NULL)
        {
            return NULL;
        }
        uint8_t count = 0;
        for(uint8_t idx = led_segs[seg][0]; idx <= led_segs[seg][1]; idx++)
        {
            arr[count++] = idx;
        }
        scene_t temp_scene = {arr, seg_size};
        pat[seg]= temp_scene;
    }
    pattern_t *output = malloc(sizeof(pattern_t));
    if(output == NULL)
    {
        return NULL;
    }
    output->disp = true;
    output->pat = pat;
    output->pdx = 0;
    output->pmax = scene_count;
    output->pat_type = PATTERN_DYNAMIC;
    output->params = NULL;
    return output;
}

pattern_t *GravityMap(void)
{
    uint8_t scene_count = 1;
    scene_t *pat = malloc(scene_count *sizeof(scene_t));
    if(pat == NULL)
    {
        return NULL;
    }
    //forward direction
    scene_t temp_scene = {NULL, 1};
    pat[0] = temp_scene;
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
    output->params = NULL;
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
    return output;
}