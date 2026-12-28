//
// led_control.c
// Brenden Zounes
// 12/3/2026
//
#include "led_control.h"
#include <stdlib.h>
#include "esp_log.h"
#include "esp_random.h"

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

// Set, clear, toggle, and test one LED
led_mask_t led_on(led_mask_t m, unsigned i)     { return (m |  (1ULL << i)); }
led_mask_t led_off(led_mask_t m, unsigned i)    { return (m & ~(1ULL << i)); }
led_mask_t led_toggle(led_mask_t m, unsigned i) { return (m ^  (1ULL << i)); }

bool led_is_on(led_mask_t m, unsigned i) 
{ 
    ESP_LOGI("LED", "Shifting 0x%016" PRIx64 " right by %u", (uint64_t)m, i);
    uint64_t o = m >> i;
    ESP_LOGI("LED", "shifted: 0x%016" PRIx64, o);
    return o & 1ULL;
}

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

RGB RGBlend(RGB c1, RGB c2, uint8_t n)
{
    RGB out;
    out.r = c1.r +(((int32_t)(c2.r - c1.r) * n) >> 8);
    out.g = c1.g +(((int32_t)(c2.g - c1.g) * n) >> 8);
    out.b = c1.b +(((int32_t)(c2.b - c1.b) * n) >> 8);
    return out;
}

void DecodeLEDMap(led_map_t *led_map, led_mask_t leds)
{
    free(led_map->leds);          // free(NULL) is safe
    led_map->leds = NULL;
    led_map->size = 0;

    leds &= LED_MASK_ALL;         // drop bits above MAX_LED
    unsigned n = __builtin_popcountll(leds);
    if (n == 0) return;

    led_map->leds = malloc(n * sizeof(uint8_t));
    if (!led_map->leds) return;

    while (leds) {
        led_map->leds[led_map->size++] = __builtin_ctzll(leds);
        leds &= leds - 1;
    }
}

void ResetLED(led_strip_handle_t strip)
{
    for (uint8_t idx = 0; idx < MAX_LED; idx++)
    {
        led_strip_set_pixel(strip, idx, 0, 0, 0);
    }
}

bool roll_random_float(float x)
{
    return ((float)esp_random() / (float)UINT32_MAX < x);
}

void set_segement(led_strip_handle_t strip, uint8_t idx, RGB clr)
{
    for(uint8_t ldx = led_segs[idx][0]; ldx <= led_segs[idx][1]; ldx++)
    {
        led_strip_set_pixel(strip, ldx, clr.r, clr.g, clr.b);
    }
}

void UpdatePos(float *pos, float ang)
{
    float new_pos = *pos + ang;
    while (new_pos >= 360.0)
    {
        new_pos -= 360.0;
    }
    while(new_pos < 0.0)
    {
        new_pos += 360.0;
    }
    *pos = new_pos;
}