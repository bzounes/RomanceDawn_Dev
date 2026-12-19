//
// pattern.h
// Brenden Zounes
// 12/18/2026
//

#include <stdlib.h>
#include "pattern.h"
#include "esp_log.h"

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
    return output;
}