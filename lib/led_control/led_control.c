//
// led_control.c
// Brenden Zounes
// 12/3/2026
//
#include "led_control.h"
#include <stdio.h>

RGB ScaleBrightness(const RGB *color, float scale)
{
    RGB output = {(uint8_t)(color->r * scale),(uint8_t)(color->g * scale),(uint8_t)(color->b * scale)};
    return output;
}

RGB lerp(const  RGB *start, const  RGB *end, float t)
{
    uint8_t r = (uint8_t)(start->r + t *((float)end->r - (float)start->r));
    uint8_t g = (uint8_t)(start->g + t *((float)end->g - (float)start->g));
    uint8_t b = (uint8_t)(start->b + t *((float)end->b - (float)start->b));
    //ESP_LOGI("LERP","R: %d G: %d B:%d", r, g, b);
     RGB output = {r,g,b};
    return output;
}

bool CompareRGB(const RGB *test, const RGB *target)
{
    if (
        test->r == target->r &&
        test->g == target->g &&
        test->b == target->b)
    {
        return true;
    }
    return false;
}