//
// pattern.h
// Brenden Zounes
// 12/18/2026
//
#ifndef PATTERN_H
#define PATTERN_H

#include <inttypes.h>
#include <stdio.h>
#include "led_control.h"

// LED Segments definitions
#define LED_S1_START 0
#define LED_S1_END 7
#define LED_S2_START 9
#define LED_S2_END 16
#define LED_S3_START 17
#define LED_S3_END 23
#define LED_S4_START 24
#define LED_S4_END 30
#define LED_S5_START 31
#define LED_S5_END 38
#define LED_S6_START 39
#define LED_S6_END 45
#define LED_S7_START 46
#define LED_S7_END 52
#define LED_S8_START 53
#define LED_S8_END 59

typedef struct
{
    float upper; // Upper range
    float mid; // Middle range
    RGB uc; // upper color
    RGB mc; // middle color
    RGB lc; // lower color
    RGB cc; // crackle color
    float crackle; // crackle chance
    uint16_t period; // how many cycles for the pattern to refresh
    float mag; //threshold deviation magnitude
} fire_param_t;

pattern_t *BuildChasePattern(void);
pattern_t *BuildFullPattern(void);
pattern_t *BuildSegRotationCW(void);
//pattern_t *BuildSegRotationCCW(void);
pattern_t *GravityMap(void);
pattern_t *BuildFire(void);

#endif 
