//
// led_control.c
// Brenden Zounes
// 12/3/2026
//
#include "led_control.h"
#include <stdlib.h>
#include "esp_log.h"
#include "esp_random.h"

// LED segment mapping
static uint8_t led_seg_0[9] = {0, 1, 2, 3, 4, 5, 6, 7, 8};
static uint8_t led_seg_1[9] = {9, 10, 11, 12, 13, 14, 15, 16, 32};
static uint8_t led_seg_2[7] = {17, 18, 19, 20, 21, 22, 23};
static uint8_t led_seg_3[8] = {24, 25, 26, 27, 28, 29, 30, 31};
static uint8_t led_seg_4[8] = {33, 34, 35, 36, 37, 38, 39, 40};
static uint8_t led_seg_5[7] = {41, 42, 43, 44, 45, 46, 47};
static uint8_t led_seg_6[7] = {48, 49, 50, 51, 52, 53, 54};
static uint8_t led_seg_7[7] = {55, 56, 57, 58, 59, 60, 61};

static led_seg_t led_segs[8] = {
    (led_seg_t){&led_seg_0[0], 9},
    (led_seg_t){&led_seg_1[0], 9},
    (led_seg_t){&led_seg_2[0], 7},
    (led_seg_t){&led_seg_3[0], 8},
    (led_seg_t){&led_seg_4[0], 8},
    (led_seg_t){&led_seg_5[0], 7},
    (led_seg_t){&led_seg_6[0], 7},
    (led_seg_t){&led_seg_7[0], 7},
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
    RGB output = {
        (uint8_t)(color->r * scale + 0.05f),
        (uint8_t)(color->g * scale + 0.05f),
        (uint8_t)(color->b * scale + 0.05f)};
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
    uint8_t *seg = led_segs[idx].arr;
    size_t lsize = led_segs[idx].size;
    for(uint8_t ldx = 0; ldx < lsize; ldx++)
    {
        led_strip_set_pixel(strip, seg[ldx], clr.r, clr.g, clr.b);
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