//
// led_control.h
// Brenden Zounes
// 12/3/2026
//
#ifndef LED_CONTROL_H
#define LED_CONTROL_H

#include <inttypes.h>
#include "led_strip.h"
#define LED_PIN 15
#define MAX_LED 62
#define BRIGHTNESS_MIN 0.025f // keeps the globe and its feedback flashes visible
#define BRIGHTNESS_MAX 0.5f
// LED Segments definitions
#define LED_S1_START 0
#define LED_S1_END 8
#define LED_S2_START 9
#define LED_S2_END 16
#define LED_S3_START 17
#define LED_S3_END 23
#define LED_S4_START 24
#define LED_S4_END 32
#define LED_S5_START 32
#define LED_S5_END 40
#define LED_S6_START 41
#define LED_S6_END 47
#define LED_S7_START 48
#define LED_S7_END 54
#define LED_S8_START 55
#define LED_S8_END 61

// data types
typedef struct 
{
    uint8_t r;
    uint8_t g;
    uint8_t b;
}RGB;

typedef struct
{
    int64_t t0;
    int64_t dur_ms;
    bool active;
    RGB *clr;
} Flash;

typedef enum
{
    TWIST_COLOR = 0,
    TWIST_BRIGHTNESS,
    TWIST_TEMPO,
    TWIST_PALLETE
} twist_mode_t;

typedef struct
{
   const RGB *pal;
   size_t size;
} palette_t;

typedef struct 
{
    uint8_t *active;
    size_t size;
} scene_t;

typedef enum
{
    PATTERN_STATIC = 0, // Single LED distribution that does not change
    PATTERN_DYNAMIC, // LED distribution changes, set during generation
    PATTERN_PROCEDUAL, // LED distribution changes, set during run time
    PATTERN_GRAVITY, // LED distribution changes with gravity
    PATTERN_ROTATION, // LED distribution changes as rotation changes
    PATTERN_TIME // LED distribution is dependent on time
} pattern_type_t;

typedef enum
{
    PNAME_FULL = 0,
    PNAME_FIRE,
    PNAME_SNOW_GLOBE,
    PNAME_RAIN,
    PNAME_SOLAR,
    PNAME_ROTATE,
    PNAME_SPARKLE,
    PNAME_LOG_POSE,
    PNAME_LED_MAP,
    PNAME_PULSE
} pattern_id_t;

typedef struct 
{
    bool disp;
    uint8_t pdx;
    uint8_t pmax;
    scene_t *pat;
    pattern_type_t pat_type;
    void *params; // optional paramters used for some patterns
    pattern_id_t name;
} pattern_t;

typedef struct 
{
    twist_mode_t twist_mode; //Mode
    bool locked; // locked state
    palette_t palette; // color palette
    void (*pattern)(void); //pattern -- TODO may need to fix
    uint8_t clr; //color index index
    uint8_t pal_idx; //palette index
    float brightness; //scaling parameter
    float pal_pos;
    uint64_t tempo; //pattern update parameter
    uint64_t step_start; //start time of the pattern step
    pattern_t *pat;
} led_state_t;

typedef uint64_t led_mask_t;

typedef struct 
{
    uint8_t *leds;
    size_t size;
}led_map_t;

#define LED_MASK_ALL ((1ULL << MAX_LED) - 1)   // low 60 bits set

// prototypes
RGB ScaleBrightness(const RGB *color, float scale);
RGB lerp(const  RGB *start, const  RGB *end, float t);
bool CompareRGB(const RGB *test, const RGB *target);
RGB RGBlend(RGB c1, RGB c2, uint8_t n);
void DecodeLEDMap(led_map_t *led_map, led_mask_t leds);

// led decoding
led_mask_t led_on(led_mask_t m, unsigned i);
led_mask_t led_off(led_mask_t m, unsigned i);
led_mask_t led_toggle(led_mask_t m, unsigned i);
bool led_is_on(led_mask_t m, unsigned i);
void ResetLED(led_strip_handle_t strip);
bool roll_random_float(float x);

// setting multiple leds in a batch
void set_segement(led_strip_handle_t strip, uint8_t idx, RGB clr);

// for updating position
void UpdatePos(float *pos, float ang);
#endif