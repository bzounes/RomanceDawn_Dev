//
// led_control.h
// Brenden Zounes
// 12/3/2026
//
#ifndef LED_CONTROL_H
#define LED_CONTROL_H

#include <inttypes.h>
#define LED_PIN 15
#define MAX_LED 60

// data types
typedef struct 
{
    uint8_t r;
    uint8_t g;
    uint8_t b;
}RGB ;

// prototypes
RGB ScaleBrightness(const RGB *color, float scale);
RGB lerp(const  RGB *start, const  RGB *end, float t);
bool CompareRGB(const RGB *test, const RGB *target);
#endif